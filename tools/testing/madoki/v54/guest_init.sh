#!/bin/sh
# Madoki #54 guest /init (busybox initramfs).  Output goes to ttyS0 between
# "=== BEGIN <name>" / "=== END" markers; analyze.py parses them.
# Kernel command line:
#   v54=on|off|k53    on: enable the #54 profile; off: leave it off;
#                     k53: apply the GOAL53 formal controls (#53 kernel)
#   v54_test=t1|t5    t1: fill + churn + release; t5: pressure run
#   v54_fill=<pct>    t1 movable fill, % of MemAvailable left (default 60)
#   v54_churn="s+pipe_mib+pt_mib+socks"   (t1, default 40+384+96+256)
#   v54_pressure="pct+seconds"            (t5, default 85+90)
#   v54_knobs="name=val+name=val"         debugfs knob overrides

export PATH=/bin
mount -t proc proc /proc
mount -t sysfs sys /sys
mount -t debugfs debugfs /sys/kernel/debug
mount -t devtmpfs dev /dev 2>/dev/null
mount -t tmpfs tmp /tmp
exec >/dev/ttyS0 2>&1

d=/sys/kernel/debug/madoki_v54
arg() { sed -n "s/.*[[:space:]]$1=\([^[:space:]]*\).*/\1/p" /proc/cmdline | tr '+' ' '; }
mode=$(arg v54); test -n "$mode" || mode=on
tst=$(arg v54_test); test -n "$tst" || tst=t1
fillpct=$(arg v54_fill); test -n "$fillpct" || fillpct=60
churn=$(arg v54_churn); test -n "$churn" || churn="40 384 96 256"
press=$(arg v54_pressure); test -n "$press" || press="85 90"
knobs=$(arg v54_knobs)

block() { echo "=== BEGIN $1"; shift; "$@" 2>&1; echo "=== END"; }
stats() { test -r $d/stats && cat $d/stats; }
verify() { test -r $d/verify && cat $d/verify; }

block identity sh -c 'uname -a; cat /proc/cmdline; cat /proc/sys/kernel/random/boot_id; echo taint=$(cat /proc/sys/kernel/tainted)'
block zoneinfo sh -c "grep -E '^Node|start_pfn|present|managed|min |low |high ' /proc/zoneinfo"

# THP profile of #51-#53 (madvise, no direct defrag)
t=/sys/kernel/mm/transparent_hugepage
printf 'madvise\n' > $t/enabled
printf 'never\n' > $t/defrag
printf '0\n' > $t/khugepaged/defrag
for p in $t/hugepages-*kB/enabled; do
	case $p in *hugepages-2048kB*) printf 'inherit\n' > $p ;; *) printf 'never\n' > $p ;; esac
done

for kv in $knobs; do
	printf '%s\n' "${kv#*=}" > "$d/${kv%%=*}" && echo "knob ${kv%%=*}=${kv#*=}"
done
if test "$mode" = on; then
	block enable sh -c "echo 1 > $d/profile; echo rc=\$?; cat $d/profile"
	sleep 1
elif test "$mode" = k53; then
	# GOAL53 20-protocol/activate_candidate.sh, same order and values
	m=/sys/kernel/debug/madoki
	for kv in cache_coherent_enabled=1 window_movable_exclude_enabled=1 \
		  window_pageblock_guard_enabled=1 window_bounds_freeze_enabled=1 \
		  window_activation_max_pageblocks=1280 fallback_filter_enabled=1 \
		  fallback_filter_validate_first_enabled=1 \
		  window_unmovable_prefer_enabled=1 cache_validation_enable_once=1 \
		  window_bestfit_enabled=1 window_bestfit_pcp_refill_enabled=1 \
		  fix1_diag_enabled=1 fix1_request_summary_enabled=1; do
		printf '%s\n' "${kv#*=}" > "$m/${kv%%=*}"
	done
	i=0
	while test $i -lt 60; do
		grep -q 'anchor_73v.*window_pb=\[[0-9]*,[0-9]*\]' $m/state &&
			! grep -q 'window_pb=\[4294967295' $m/state && break
		sleep 1; i=$((i+1))
	done
	block k53 sh -c "echo window_wait_s=$i; grep -o 'window_pb=\[[0-9,]*\]' $m/state | head -1"
fi
block stats.base stats
block verify.base verify

# 1 Hz sampler (compact): window bounds, free, Ki and resize counters
touch /tmp/sampling
(
	n=0
	while test -e /tmp/sampling; do
		if test -r $d/stats; then
			echo "SAMPLE t=$n $(grep -E '^(window_blocks|v54\.(win_start|nr_free|nr_ext|ki_hit|ki_miss|expand_sync|expand_async|expand_reject_cost|shrink_slack|shrink_pressure|loans|unmov_in_pages|unmov_out_pages|movable_in_other|pressure_ticks)) ' $d/stats | awk '{printf "%s=%s ", $1, $2}') avail=$(awk '/MemAvailable/{print $2}' /proc/meminfo)"
		else
			echo "SAMPLE t=$n avail=$(awk '/MemAvailable/{print $2}' /proc/meminfo)"
		fi
		n=$((n+1))
		sleep 1
	done
) &

case $tst in
t1)
	/bin/v54_stress fill $fillpct &
	fillpid=$!
	sleep 2
	while ! grep -q . /proc/$fillpid/status 2>/dev/null; do sleep 1; done
	sleep 8
	block stats.filled stats
	block verify.filled verify
	block attr.filled cat $d/window_attr
	if test -w $d/evac_probe; then
		ws=$(awk '/^v54.win_start /{print $2}' $d/stats)
		we=$(awk '/^v54.win_end /{print $2}' $d/stats)
		p=$ws
		while test $p -lt $we; do echo $p > $d/evac_probe; p=$((p + 512)); done
		block probe sh -c "dmesg | grep 'madoki_v54 probe' | tail -64"
	fi
	echo "=== BEGIN churn"
	/bin/v54_stress churn $churn
	echo "churn_rc=$?"
	echo "=== END"
	block stats.churned stats
	block verify.churned verify
	block attr.churned cat $d/window_attr
	sleep 15
	block stats.released stats
	block verify.released verify
	# release cached empty slabs so edge blocks can become unmovable-free
	for f in /sys/kernel/slab/*/shrink; do echo 1 > $f 2>/dev/null; done
	sleep 10
	block stats.slabshrunk stats
	block verify.slabshrunk verify
	block blocks.slabshrunk cat $d/blocks
	kill $fillpid; wait $fillpid 2>/dev/null
	sleep 10
	block stats.unfilled stats
	block verify.unfilled verify
	block attr.unfilled cat $d/window_attr
	;;
t5)
	# unmovable churn fills (and grows) the window, then frees it; the
	# movable pressure that follows meets a window holding free memory
	echo "=== BEGIN churn"
	/bin/v54_stress churn 20 512 64 128
	echo "churn_rc=$?"
	echo "=== END"
	block stats.churned stats
	echo "=== BEGIN pressure"
	/bin/v54_stress pressure $press
	echo "pressure_rc=$?"
	echo "=== END"
	sleep 5
	block stats.post stats
	block verify.post verify
	;;
t4)
	# best-fit oracle on every 16th Ki pick during fill + churn
	echo 16 > $d/oracle_every
	/bin/v54_stress fill $fillpct &
	fillpid=$!
	sleep 8
	echo "=== BEGIN churn"
	/bin/v54_stress churn 20 256 64 128
	echo "churn_rc=$?"
	echo "=== END"
	kill $fillpid; wait $fillpid 2>/dev/null
	block stats.post stats
	block verify.post verify
	;;
t6)
	# invariants under compaction, reclaim, THP and contiguous allocation,
	# with profile off/on cycles while unmovable churn runs
	printf 'always\n' > $t/enabled
	printf '1\n' > $t/khugepaged/defrag
	/bin/v54_stress thp 512 &
	thppid=$!
	/bin/v54_stress churn 60 384 64 128 > /tmp/churn.log 2>&1 &
	cpid=$!
	for c in 1 2 3; do
		sleep 5
		echo 1 > /proc/sys/vm/compact_memory
		block verify.compact$c verify
		echo 3 > /proc/sys/vm/drop_caches
		block verify.drop$c verify
		g=/sys/kernel/mm/hugepages/hugepages-1048576kB/nr_hugepages
		if test -w $g; then
			echo 1 > $g
			block gigantic$c sh -c "echo nr=\$(cat $g)"
			echo 0 > $g
		fi
		block verify.contig$c verify
		if test "$mode" = on; then
			echo 0 > $d/profile
			block verify.off$c verify
			sleep 2
			echo 1 > $d/profile
			sleep 1
			block verify.on$c verify
		fi
	done
	wait $cpid
	echo "churn_rc=$?"
	kill $thppid; wait $thppid 2>/dev/null
	block stats.post stats
	block verify.post verify
	;;
esac

rm -f /tmp/sampling
sleep 2
block vmstat grep -E '^(oom_kill|allocstall|compact_|pgmigrate_|thp_fault)' /proc/vmstat
block meminfo cat /proc/meminfo
block oom sh -c "dmesg | grep -E 'invoked oom-killer|Out of memory|Killed process|page allocation failure|BUG:|WARNING:|circular locking|inconsistent lock state|Bad page' | head -40"
block dmesg_tail sh -c 'dmesg | tail -60'
block final sh -c 'echo taint=$(cat /proc/sys/kernel/tainted)'
echo "=== GUEST COMPLETE"
sync
poweroff -f
