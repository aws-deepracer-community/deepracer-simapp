#!/usr/bin/env python3
"""
Snapshot the health of a running simapp (robomaker) container, to spot slow degradation such as
a falling real-time factor or growing memory over long runs.

Run it on the Docker host at intervals (for example at 0 h, 1 h, 6 h, 12 h, 24 h):

    python3 simapp_status.py <container>
    python3 simapp_status.py <container> --ros       # also count ROS nodes and service clients
    python3 simapp_status.py <container> --no-exec   # host-side reads only, nothing run inside

Each run samples for --interval seconds, prints a report and appends one record to a history
file (~/.simapp-status/<container>.jsonl). Later runs show the first and the previous sample of
the same container start next to the current one.

Needs only docker and python3 on the host; nothing is installed in the container. Every probe is
optional: one that fails is reported as n/a and the rest still run.
"""
import argparse
import datetime
import glob
import json
import os
import re
import subprocess
import sys
import threading
import time

DOCKER = os.environ.get('DOCKER', 'docker')
MB = 1024.0 * 1024.0

# Runs inside the container, fed on stdin so its text is not in any process's command line.
# It borrows the environment of the Gazebo server (PATH, GZ_PARTITION, ROS_DOMAIN_ID, ...), reads
# two world statistics messages $1 seconds apart and, if $2 is 1, counts ROS nodes and clients.
PROBE_SCRIPT = r'''
gap="$1"; do_ros="$2"
gzpid=""; best=0
for d in /proc/[0-9]*; do
  pid="${d#/proc/}"
  [ "$pid" = "$$" ] && continue
  cmd=$(tr '\0' ' ' < "$d/cmdline" 2>/dev/null) || continue
  case "$cmd" in
    *"gz sim"*|*gz-sim*) ;;
    *) continue ;;
  esac
  n=$(ls "$d/task" 2>/dev/null | wc -l)
  if [ "$n" -gt "$best" ]; then best="$n"; gzpid="$pid"; fi
done
echo "GZPID=$gzpid"
if [ -n "$gzpid" ]; then
  while IFS= read -r -d '' kv; do
    case "$kv" in *=*) export "$kv" 2>/dev/null ;; esac
  done < "/proc/$gzpid/environ"
fi
topic=$(timeout 20 gz topic -l </dev/null 2>/dev/null | grep -m1 -E '^/world/[^/]+/stats$')
echo "STATS_TOPIC=$topic"
if [ -n "$topic" ]; then
  echo "STATS_BEGIN"; timeout 20 gz topic -e -t "$topic" -n 1 </dev/null 2>/dev/null; echo "STATS_END"
  sleep "$gap" </dev/null
  echo "STATS_BEGIN"; timeout 20 gz topic -e -t "$topic" -n 1 </dev/null 2>/dev/null; echo "STATS_END"
fi
if [ "$do_ros" = "1" ]; then
  echo "ROS_BEGIN"
  timeout 60 python3 -c '
import time
import rclpy
rclpy.init()
node = rclpy.create_node("simapp_status_probe")
time.sleep(5.0)
print("NODES", len(node.get_node_names_and_namespaces()))
for name, _ in sorted(node.get_service_names_and_types()):
    if name.startswith("/deepracer/"):
        print("SVC", name, node.count_clients(name), node.count_services(name))
node.destroy_node()
rclpy.shutdown()
' </dev/null 2>&1
  echo "ROS_END"
fi
'''


def run(cmd, timeout=30, stdin=None):
    """Run a command; return (returncode, stdout, stderr) and never raise."""
    try:
        res = subprocess.run(cmd, input=stdin, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                             timeout=timeout, universal_newlines=True, errors='replace')
        return res.returncode, res.stdout, res.stderr
    except subprocess.TimeoutExpired:
        return 124, '', 'timed out after %d s' % timeout
    except OSError as ex:
        return 127, '', str(ex)


def read_file(path):
    try:
        with open(path, errors='replace') as handle:
            return handle.read()
    except OSError:
        return None


def parse_size(text):
    """'3.5GiB' -> bytes"""
    match = re.match(r'\s*([\d.]+)\s*([kKMGT]?i?B)', text or '')
    if not match:
        return None
    unit = match.group(2)
    base = 1024.0 if 'i' in unit else 1000.0
    power = {'B': 0, 'K': 1, 'M': 2, 'G': 3, 'T': 4}[unit[0].upper()]
    return float(match.group(1)) * base ** power


def parse_docker_time(text):
    """'2026-12-30T20:44:01.123456789Z' -> epoch seconds"""
    match = re.match(r'(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d)(?:\.\d+)?(Z|[+-]\d\d:\d\d)?$', text.strip())
    if not match:
        return None
    stamp = datetime.datetime.strptime(match.group(1), '%Y-%m-%dT%H:%M:%S')
    offset = datetime.timedelta(0)
    if match.group(2) and match.group(2) != 'Z':
        sign = 1 if match.group(2)[0] == '+' else -1
        offset = sign * datetime.timedelta(hours=int(match.group(2)[1:3]), minutes=int(match.group(2)[4:6]))
    return (stamp - offset - datetime.datetime(1970, 1, 1)).total_seconds()


def short_name(args):
    """A readable label for a process command line."""
    words = args.split()
    if not words:
        return '?'
    name = os.path.basename(words[0])
    if name == 'gz' and len(words) > 1:
        name += ' ' + words[1]
    elif re.match(r'(python[\d.]*|ruby[\d.]*|bash|sh|timeout|xvfb-run)$', name):
        rest = [w for w in words[1:] if not w.startswith('-')]
        if '-m' in words[1:3] and len(words) > words.index('-m') + 1:
            rest = [words[words.index('-m') + 1]]
        if rest:
            name += ' ' + ' '.join(os.path.basename(w) for w in rest[:2])
    return name[:38]


# ---------------------------------------------------------------- docker / host readers

def docker_top(container):
    """Processes of the container with host PIDs: {pid: {...}}; None if docker top fails."""
    code, out, _ = run([DOCKER, 'top', container, '-eo', 'pid,ppid,nlwp,rss,vsz,etimes,cputimes,args'])
    if code != 0:
        return None
    procs = {}
    for line in out.splitlines()[1:]:
        cols = line.split(None, 7)
        if len(cols) < 8 or not cols[0].isdigit():
            continue
        procs[int(cols[0])] = {'name': short_name(cols[7]), 'args': cols[7][:200],
                               'threads': int(cols[2]), 'rss_mb': int(cols[3]) / 1024.0,
                               'etimes': int(cols[5]), 'cputimes': int(cols[6])}
    return procs


def thread_ticks(pid):
    """{tid: (thread name, utime + stime ticks)} from the host /proc; None if not readable."""
    try:
        tids = os.listdir('/proc/%d/task' % pid)
    except OSError:
        return None
    threads = {}
    for tid in tids:
        stat = read_file('/proc/%d/task/%s/stat' % (pid, tid))
        if not stat or ')' not in stat:
            continue
        fields = stat[stat.rfind(')') + 2:].split()
        if len(fields) > 12:
            threads[int(tid)] = (stat[stat.find('(') + 1:stat.rfind(')')], int(fields[11]) + int(fields[12]))
    return threads


def proc_memory(pid):
    """Memory, thread and fd counts from the host /proc; missing items are left out."""
    info = {}
    status = read_file('/proc/%d/status' % pid) or ''
    for key, name in (('VmRSS', 'rss_mb'), ('RssAnon', 'anon_mb'), ('VmSwap', 'swap_mb')):
        match = re.search(r'^%s:\s+(\d+) kB' % key, status, re.M)
        if match:
            info[name] = int(match.group(1)) / 1024.0
    match = re.search(r'^Threads:\s+(\d+)', status, re.M)
    if match:
        info['threads'] = int(match.group(1))
    try:
        info['fds'] = len(os.listdir('/proc/%d/fd' % pid))
    except OSError:
        pass
    return info


def cgroup_stats(pid):
    """cgroup v2 CPU throttling and memory split of the container; {} if not available."""
    text = read_file('/proc/%d/cgroup' % pid) or ''
    match = re.search(r'^0::(.*)$', text, re.M)
    if not match:
        return {}
    base = '/sys/fs/cgroup' + match.group(1)
    stats = {}
    cpu = dict(line.split()[:2] for line in (read_file(base + '/cpu.stat') or '').splitlines() if ' ' in line)
    if 'throttled_usec' in cpu:
        stats['throttled_s'] = int(cpu['throttled_usec']) / 1e6
        stats['nr_throttled'] = int(cpu.get('nr_throttled', 0))
    mem = dict(line.split()[:2] for line in (read_file(base + '/memory.stat') or '').splitlines() if ' ' in line)
    for key in ('anon', 'file', 'kernel', 'shmem'):
        if key in mem:
            stats[key + '_mb'] = int(mem[key]) / MB
    return stats


def docker_stats(container, result):
    code, out, _ = run([DOCKER, 'stats', '--no-stream', '--format', '{{.CPUPerc}}|{{.MemUsage}}|{{.PIDs}}',
                        container], timeout=30)
    cols = out.strip().split('|')
    if code != 0 or len(cols) != 3:
        return
    try:
        result['cpu_pct'] = float(cols[0].strip().rstrip('%'))
        result['pids'] = int(cols[2])
    except ValueError:
        pass
    used = parse_size(cols[1].split('/')[0])
    if used is not None:
        result['mem_mb'] = used / MB


def host_stats():
    stats = {'cores': os.cpu_count()}
    loadavg = read_file('/proc/loadavg')
    if loadavg:
        stats['load1'] = float(loadavg.split()[0])
    meminfo = dict(re.findall(r'^(\w+):\s+(\d+) kB', read_file('/proc/meminfo') or '', re.M))
    if 'MemAvailable' in meminfo:
        stats['mem_avail_gb'] = int(meminfo['MemAvailable']) / 1024.0 / 1024.0
    if 'SwapTotal' in meminfo and 'SwapFree' in meminfo:
        stats['swap_used_mb'] = (int(meminfo['SwapTotal']) - int(meminfo['SwapFree'])) / 1024.0
    mhz = [float(v) for v in re.findall(r'^cpu MHz\s*:\s*([\d.]+)', read_file('/proc/cpuinfo') or '', re.M)]
    if mhz:
        stats['cpu_mhz'] = sum(mhz) / len(mhz)
    temps = []
    for path in glob.glob('/sys/class/thermal/thermal_zone*/temp'):
        text = read_file(path)
        if text and text.strip().lstrip('-').isdigit():
            temps.append(int(text) / 1000.0)
    if temps:
        stats['temp_c'] = max(temps)
    code, out, _ = run(['nvidia-smi', '--query-gpu=utilization.gpu,memory.used,temperature.gpu',
                        '--format=csv,noheader,nounits'], timeout=15)
    if code == 0:
        try:
            gpus = [[float(v) for v in line.split(',')] for line in out.strip().splitlines()]
            stats['gpu_util_pct'] = max(g[0] for g in gpus)
            stats['gpu_mem_mb'] = sum(g[1] for g in gpus)
            stats['gpu_temp_c'] = max(g[2] for g in gpus)
        except (ValueError, IndexError):
            pass
    return stats


# ---------------------------------------------------------------- simulation speed probes

def parse_simtrace(text):
    """Agent stepping rates from SIM_TRACE_LOG lines, which carry both sim time and wall time."""
    rows = []
    for line in text.splitlines():
        start = line.find('SIM_TRACE_LOG:')
        if start < 0:
            continue
        parts = line[start + len('SIM_TRACE_LOG:'):].strip().split(',')
        if len(parts) < 19:
            continue
        try:
            # The action field may itself contain commas, so the tail is indexed from the end.
            rows.append((int(parts[0]), int(parts[1]), float(parts[-5]), float(parts[-1])))
        except ValueError:
            continue
    sim = wall = 0.0
    steps = 0
    for prev, cur in zip(rows, rows[1:]):
        d_sim, d_wall = cur[2] - prev[2], cur[3] - prev[3]
        if cur[0] == prev[0] and cur[1] == prev[1] + 1 and d_sim > 0 and d_wall > 0:
            sim, wall, steps = sim + d_sim, wall + d_wall, steps + 1
    if steps < 5:
        return {}
    return {'rtf': sim / wall, 'steps_per_sim_s': steps / sim, 'steps_per_wall_s': steps / wall,
            'steps': steps, 'last_episode': rows[-1][0]}


def docker_logs(container, window, result):
    code, out, err = run([DOCKER, 'logs', '--since', '%ds' % window, container], timeout=60)
    if code == 0:
        result.update(parse_simtrace(out + '\n' + err))


def parse_world_stats(block):
    """One gz.msgs.WorldStatistics message in protobuf text format; zero-valued fields are omitted."""
    if 'sim_time' not in block and 'real_time' not in block and 'iterations' not in block:
        return None

    def duration(name):
        match = re.search(r'\b%s\s*\{([^}]*)\}' % name, block)
        if not match:
            return 0.0
        sec = re.search(r'\bsec:\s*(-?\d+)', match.group(1))
        nsec = re.search(r'\bnsec:\s*(-?\d+)', match.group(1))
        return (int(sec.group(1)) if sec else 0) + (int(nsec.group(1)) if nsec else 0) * 1e-9

    iterations = re.search(r'^\s*iterations:\s*(\d+)', block, re.M)
    reported = re.search(r'^\s*real_time_factor:\s*([-\d.eE+]+)', block, re.M)
    return {'sim': duration('sim_time'), 'real': duration('real_time'),
            'iterations': int(iterations.group(1)) if iterations else 0,
            'reported_rtf': float(reported.group(1)) if reported else None,
            'paused': bool(re.search(r'^\s*paused:\s*true', block, re.M))}


def parse_probe(out, gz, ros):
    """Fill gz and ros dicts from the output of PROBE_SCRIPT."""
    stats = [parse_world_stats(b) for b in re.findall(r'STATS_BEGIN\n(.*?)STATS_END', out, re.S)]
    stats = [s for s in stats if s]
    if stats:
        last = stats[-1]
        gz.update(sim_time=last['sim'], real_time=last['real'], paused=last['paused'],
                  rtf_reported=last['reported_rtf'])
        if last['real'] > 0:
            gz['rtf_since_start'] = last['sim'] / last['real']
        if len(stats) == 2 and last['real'] > stats[0]['real']:
            d_real = last['real'] - stats[0]['real']
            gz['rtf'] = (last['sim'] - stats[0]['sim']) / d_real
            gz['iterations_per_s'] = (last['iterations'] - stats[0]['iterations']) / d_real
    elif 'GZPID=\n' in out:
        gz['error'] = 'no "gz sim" process found in the container'
    elif 'STATS_TOPIC=\n' in out:
        gz['error'] = 'no /world/<name>/stats topic found by "gz topic -l"'
    else:
        gz['error'] = 'no statistics message received'

    match = re.search(r'ROS_BEGIN\n(.*?)ROS_END', out, re.S)
    if match:
        nodes = re.search(r'^NODES (\d+)$', match.group(1), re.M)
        if nodes:
            ros['nodes'] = int(nodes.group(1))
            ros['clients'] = {name: int(count) for name, count, _ in
                              re.findall(r'^SVC (\S+) (\d+) (\d+)$', match.group(1), re.M)}
        else:
            ros['error'] = (match.group(1).strip().splitlines() or ['no output'])[-1][:200]


def container_probe(container, interval, want_ros, gz, ros):
    code, out, err = run([DOCKER, 'exec', '-i', container, 'bash', '-s', '--', str(interval),
                          '1' if want_ros else '0'], timeout=interval + 180, stdin=PROBE_SCRIPT)
    if code != 0 and 'GZPID=' not in out:
        gz['error'] = 'docker exec failed: ' + (err.strip().splitlines() or ['exit %d' % code])[-1][:200]
        return
    parse_probe(out, gz, ros)


# ---------------------------------------------------------------- sampling

def sample(container, args):
    code, out, err = run([DOCKER, 'inspect', '--format',
                          '{{.Id}}|{{.Name}}|{{.State.StartedAt}}|{{.State.Running}}', container])
    cols = out.strip().split('|')
    if code != 0 or len(cols) != 4:
        sys.exit('Cannot inspect container "%s": %s' % (container, err.strip() or out.strip()))
    if cols[3] != 'true':
        sys.exit('Container "%s" is not running.' % container)
    started = parse_docker_time(cols[2])
    record = {'ts': time.time(), 'container_id': cols[0][:12], 'name': cols[1].lstrip('/'),
              'started_at': cols[2], 'interval': args.interval,
              'uptime_s': time.time() - started if started else None,
              'gz': {}, 'ros': {}, 'trace': {}, 'docker': {}, 'cgroup': {}, 'procs': {}, 'threads': []}

    workers = [threading.Thread(target=docker_stats, args=(container, record['docker'])),
               threading.Thread(target=docker_logs, args=(container, args.log_window, record['trace']))]
    if args.no_exec:
        record['gz']['error'] = 'skipped (--no-exec)'
    else:
        workers.append(threading.Thread(target=container_probe, args=(
            container, args.interval, args.ros, record['gz'], record['ros'])))
    for worker in workers:
        worker.start()

    procs = docker_top(container)
    if procs is None:
        sys.exit('docker top failed for container "%s".' % container)
    before = {pid: thread_ticks(pid) for pid in procs}
    t_before = time.monotonic()
    time.sleep(args.interval)
    after = {pid: thread_ticks(pid) for pid in procs}
    elapsed = time.monotonic() - t_before
    procs_after = docker_top(container) or {}
    record['host_proc'] = any(v is not None for v in after.values())

    ticks = float(os.sysconf('SC_CLK_TCK'))
    for pid, proc in procs.items():
        entry = {'name': proc['name'], 'threads': proc['threads'], 'rss_mb': proc['rss_mb']}
        if before.get(pid) is not None and after.get(pid) is not None:
            cpu = 0.0
            for tid, (name, end) in after[pid].items():
                if tid in before[pid]:
                    pct = 100.0 * (end - before[pid][tid][1]) / ticks / elapsed
                    cpu += pct
                    if pct >= 0.5:
                        record['threads'].append({'cpu_pct': pct, 'pid': pid, 'thread': name, 'proc': proc['name']})
            entry['cpu_pct'] = cpu
            entry.update(proc_memory(pid))
        elif pid in procs_after:
            # No host /proc access (remote or non-Linux Docker): whole-second CPU counters only.
            entry['cpu_pct'] = 100.0 * (procs_after[pid]['cputimes'] - proc['cputimes']) / elapsed
        record['procs'][str(pid)] = entry
    record['threads'].sort(key=lambda t: -t['cpu_pct'])
    record['threads'] = record['threads'][:40]
    if procs:
        record['cgroup'] = cgroup_stats(min(procs))
    record['host'] = host_stats()

    for worker in workers:
        worker.join()
    return record


# ---------------------------------------------------------------- report

def fmt(value, spec):
    return '-' if value is None else format(value, spec)


def lookup(record, path):
    for key in path:
        if not isinstance(record, dict) or record.get(key) is None:
            return None
        record = record[key]
    return record


def table(title, rows, cur, first, prev):
    print('\n%s' % title)
    print('  %-34s%12s%12s%12s' % ('', 'now', 'first', 'prev'))
    for label, path, spec in rows:
        values = [lookup(r, path) for r in (cur, first, prev)]
        if all(v is None for v in values):
            continue
        print('  %-34s%12s%12s%12s' % ((label,) + tuple(fmt(v, spec) for v in values)))


def clock(ts):
    return time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(ts))


def hms(seconds):
    if seconds is None:
        return '?'
    return '%d:%02d:%02d' % (seconds // 3600, seconds % 3600 // 60, seconds % 60)


def report(cur, first, prev, top):
    print('simapp status  %s (%s)  %s  up %s' % (cur['name'], cur['container_id'], clock(cur['ts']),
                                                 hms(cur['uptime_s'])))
    if first:
        print('first sample %s (up %s), previous %s (up %s)' % (
            clock(first['ts']), hms(first['uptime_s']), clock(prev['ts']), hms(prev['uptime_s'])))
    else:
        print('first sample of this container start; later runs compare against it')

    window = '%d s' % cur['interval']
    table('SIMULATION SPEED', [
        ('gz RTF, last ' + window, ('gz', 'rtf'), '.3f'),
        ('gz RTF, average since start', ('gz', 'rtf_since_start'), '.3f'),
        ('gz RTF, as reported by gz', ('gz', 'rtf_reported'), '.3f'),
        ('gz iterations per real second', ('gz', 'iterations_per_s'), '.0f'),
        ('gz sim time (s)', ('gz', 'sim_time'), '.0f'),
        ('agent RTF (from sim trace)', ('trace', 'rtf'), '.3f'),
        ('agent steps per sim second', ('trace', 'steps_per_sim_s'), '.2f'),
        ('agent steps per wall second', ('trace', 'steps_per_wall_s'), '.2f'),
        ('episode', ('trace', 'last_episode'), 'd'),
    ], cur, first, prev)
    if cur['gz'].get('error'):
        print('  gz statistics: n/a - %s' % cur['gz']['error'])
    if cur['gz'].get('paused'):
        print('  note: the world is paused')
    if not cur['trace']:
        print('  sim trace: n/a - no agent steps in the recent container log (between episodes?)')

    table('CONTAINER', [
        ('cpu % (docker stats)', ('docker', 'cpu_pct'), '.0f'),
        ('memory MB (docker stats)', ('docker', 'mem_mb'), '.0f'),
        ('  anonymous MB', ('cgroup', 'anon_mb'), '.0f'),
        ('  page cache MB', ('cgroup', 'file_mb'), '.0f'),
        ('  kernel MB', ('cgroup', 'kernel_mb'), '.0f'),
        ('threads + processes', ('docker', 'pids'), 'd'),
        ('cpu throttled, total s', ('cgroup', 'throttled_s'), '.1f'),
    ], cur, first, prev)

    table('HOST', [
        ('load average 1 min (%s cores)' % cur['host'].get('cores'), ('host', 'load1'), '.1f'),
        ('memory available GB', ('host', 'mem_avail_gb'), '.1f'),
        ('swap used MB', ('host', 'swap_used_mb'), '.0f'),
        ('cpu frequency MHz, mean', ('host', 'cpu_mhz'), '.0f'),
        ('hottest thermal zone C', ('host', 'temp_c'), '.0f'),
        ('gpu utilisation %', ('host', 'gpu_util_pct'), '.0f'),
        ('gpu memory used MB', ('host', 'gpu_mem_mb'), '.0f'),
        ('gpu temperature C', ('host', 'gpu_temp_c'), '.0f'),
    ], cur, first, prev)

    def memory(entry):
        if not entry:
            return None
        return entry.get('anon_mb', entry.get('rss_mb'))

    hours = (cur['ts'] - first['ts']) / 3600.0 if first else 0.0
    ranked = sorted(cur['procs'].items(), key=lambda kv: -(kv[1].get('cpu_pct') or 0.0))
    shown = [kv for kv in ranked if (kv[1].get('cpu_pct') or 0) >= 1.0 or kv[1].get('rss_mb', 0) >= 100.0][:top]
    if not shown:
        shown = sorted(ranked, key=lambda kv: -kv[1].get('rss_mb', 0))[:5]
    print('\nPROCESSES  (cpu over %s; mem = anonymous MB, or RSS if not readable; d = change)' % window)
    print('  %7s %-38s %6s %8s %9s %9s %7s %5s %6s %5s %6s' % (
        'pid', 'process', 'cpu%', 'mem', 'd first', 'd prev', 'MB/h', 'thr', 'd thr', 'fds', 'd fds'))
    def change(now, before, spec):
        return '-' if now is None or before is None else format(now - before, spec)

    for pid, entry in shown:
        # A pid seen under another name belongs to a different process; do not compare with it.
        old = (first or {}).get('procs', {}).get(pid) or {}
        last = (prev or {}).get('procs', {}).get(pid) or {}
        old = old if old.get('name') == entry['name'] else {}
        last = last if last.get('name') == entry['name'] else {}
        mem = memory(entry)
        rate = '-'
        if hours >= 0.15 and mem is not None and memory(old) is not None:
            rate = format((mem - memory(old)) / hours, '+.1f')
        print('  %7s %-38s %6s %8s %9s %9s %7s %5s %6s %5s %6s' % (
            pid, entry['name'], fmt(entry.get('cpu_pct'), '.0f'), fmt(mem, '.0f'),
            change(mem, memory(old), '+.0f'), change(mem, memory(last), '+.0f'), rate,
            fmt(entry.get('threads'), 'd'), change(entry.get('threads'), old.get('threads'), '+d'),
            fmt(entry.get('fds'), 'd'), change(entry.get('fds'), old.get('fds'), '+d')))

    if cur['threads']:
        def thread_totals(record):
            # Threads of one process often share a name; add them up so the comparison is stable.
            totals = {}
            for item in (record or {}).get('threads', []):
                key = (item['proc'], item['thread'])
                totals[key] = totals.get(key, 0.0) + item['cpu_pct']
            return totals

        now_cpu, old_cpu, last_cpu = thread_totals(cur), thread_totals(first), thread_totals(prev)
        print('\nBUSIEST THREADS  (cpu %% of one core over %s, same-named threads of a process summed)' % window)
        print('  %6s %8s %8s  %-18s %s' % ('now', 'first', 'prev', 'thread', 'process'))
        for key, pct in sorted(now_cpu.items(), key=lambda kv: -kv[1])[:top]:
            print('  %6.0f %8s %8s  %-18s %s' % (pct, fmt(old_cpu.get(key), '.0f'), fmt(last_cpu.get(key), '.0f'),
                                                 key[1], key[0]))
    elif not cur.get('host_proc'):
        print('\nPer-thread CPU and anonymous memory: n/a - /proc of the container processes is not '
              'readable from here (run on the Docker host itself).')

    ros = cur['ros']
    if ros.get('error'):
        print('\nROS: n/a - %s' % ros['error'])
    elif 'nodes' in ros:
        print('\nROS')
        print('  %-34s%12s%12s%12s' % ('', 'now', 'first', 'prev'))
        print('  %-34s%12s%12s%12s' % ('nodes', ros['nodes'], fmt(lookup(first, ('ros', 'nodes')), 'd'),
                                       fmt(lookup(prev, ('ros', 'nodes')), 'd')))
        total = [sum(r['ros']['clients'].values()) if r and r['ros'].get('clients') is not None else None
                 for r in (cur, first, prev)]
        print('  %-34s%12s%12s%12s' % (('service clients on /deepracer/*',) + tuple(fmt(v, 'd') for v in total)))
        for name, count in sorted(ros['clients'].items()):
            before = lookup(first, ('ros', 'clients', name))
            if before is not None and before != count:
                print('    %-40s %d (was %d)' % (name, count, before))


def load_history(path, started_at):
    records = []
    try:
        with open(path) as handle:
            for line in handle:
                try:
                    item = json.loads(line)
                except ValueError:
                    continue
                if item.get('started_at') == started_at:
                    records.append(item)
    except OSError:
        pass
    return records


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('container', help='name or id of the simapp (robomaker) container')
    parser.add_argument('--interval', type=int, default=10, help='sampling window in seconds (default 10)')
    parser.add_argument('--log-window', type=int, default=300,
                        help='seconds of container log to scan for agent steps (default 300)')
    parser.add_argument('--ros', action='store_true',
                        help='also count ROS nodes and /deepracer service clients (starts a short-lived node)')
    parser.add_argument('--no-exec', action='store_true',
                        help='run nothing inside the container; skips the Gazebo and ROS probes')
    parser.add_argument('--top', type=int, default=12, help='rows in the process and thread tables (default 12)')
    parser.add_argument('--history', help='history file (default ~/.simapp-status/<container name>.jsonl)')
    parser.add_argument('--no-save', action='store_true', help='do not append this sample to the history')
    args = parser.parse_args()
    if args.interval < 1:
        parser.error('--interval must be at least 1')

    record = sample(args.container, args)
    path = args.history or os.path.join(os.path.expanduser('~'), '.simapp-status', record['name'] + '.jsonl')
    history = load_history(path, record['started_at'])
    report(record, history[0] if history else None, history[-1] if history else None, args.top)
    if not args.no_save:
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, 'a') as handle:
            handle.write(json.dumps(record) + '\n')
        print('\nsample %d saved to %s' % (len(history) + 1, path))


if __name__ == '__main__':
    main()
