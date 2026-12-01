#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# Madoki #54 guest /init (busybox initramfs).  Output goes to ttyS0 between
# "=== BEGIN <name>" / "=== END" markers; analyze.py parses them.
# Kernel command line:
#   v54=on|off|k53    on: enable the #54 profile; off: leave it off;
#                     k53: apply the GOAL53 formal controls (#53 kernel)
#   v54_test=t1|t4|t5|t6|t7|t8|t9|t10|t11|t12|t13|t14
#                     t1: fill + churn + release; t5: pressure run;
#                     t7: long soak (v54_soak seconds, default 3600);
#                     t8: #56 Ki free-list torture (ki_torture) under pressure;
#                     t9: #56 memory offline next to and inside the window;
#                     t10: #56 re-verification: t7 soak with adjustable intensity,
#                     Ki tree sizes sampled, optional CoreMark-PRO pause
#                     t11: #57 Ki operation cost (ki_timing) under the in-kernel
#                     torture: v57_reps x (rand v56_tt s, frag v56_mib)
#                     t13: #60 per-request extension acceptance (ext_test)
#                     after a movable tmpfs fill of v60_fill % of MemAvailable
#                     t14: #61 side table, near-edge fallback, cover,
#                     clean-block evacuation, shrinker hold and compaction
#                     (cover_test), after the same fill
#   (no madoki_v54=early on the command line: v54=on enables the profile
#   here, a late start)
#   v57_reps=<n>      t11 repetitions (default 3)
#   v60_fill=<pct>    t13 tmpfs fill, % of MemAvailable (default 55)
#   v56_unmov=<pct>   t10 unmovable wave peak, % of MemTotal (default 25)
#   v56_floor=<pct>   t10 movable floor, % of starting MemAvailable (default 2)
#   v56_cm=<s>        t10: pause the soak at this second and run CoreMark-PRO
#                     (/cm/*.exe, certify-all command lines; 0 = never)
#   v56_cmctx=<n>     t10 CoreMark-PRO "best" contexts (default 4)
#   v56_tt=<s>        t8 seconds of the main torture phase (default 300)
#   v56_mib=<mib>     t8 live MiB held by the torture threads (default 512)
#   v54_si=<s>        sampler interval in seconds (default 1)
#   v58_respawn=1     t10: re-fork soak children killed by the OOM killer
#   v58_ramp=<a>+<b>  t10: edge ramp, wave w peaks at a + b*w % of MemTotal
#   v58_recl=<pct>    t10: reclaimable (negative dentry) waves, % of MemTotal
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
si=$(arg v54_si); test -n "$si" || si=1
soak_s=$(arg v54_soak); test -n "$soak_s" || soak_s=3600
tt_s=$(arg v56_tt); test -n "$tt_s" || tt_s=300
tt_mib=$(arg v56_mib); test -n "$tt_mib" || tt_mib=512
unmov_pct=$(arg v56_unmov); test -n "$unmov_pct" || unmov_pct=25
floor_pct=$(arg v56_floor); test -n "$floor_pct" || floor_pct=2
cm_at=$(arg v56_cm); test -n "$cm_at" || cm_at=0
cm_ctx=$(arg v56_cmctx); test -n "$cm_ctx" || cm_ctx=4
reps=$(arg v57_reps); test -n "$reps" || reps=3
v58_respawn=$(arg v58_respawn); test -n "$v58_respawn" || v58_respawn=0
v58_ramp=$(arg v58_ramp)
v58_recl=$(arg v58_recl); test -n "$v58_recl" || v58_recl=0
v60_fill=$(arg v60_fill); test -n "$v60_fill" || v60_fill=55

block() { echo "=== BEGIN $1"; shift; "$@" 2>&1; echo "=== END"; }
stats() { test -r $d/stats && cat $d/stats; }
verify() { test -r $d/verify && cat $d/verify; }
sidetable() { test -r $d/sidetable && cat $d/sidetable; }

block identity sh -c 'uname -a; cat /proc/cmdline; cat /proc/sys/kernel/random/boot_id; echo taint=$(cat /proc/sys/kernel/tainted)'
block zoneinfo sh -c "grep -E '^Node|start_pfn|present|managed|min |low |high ' /proc/zoneinfo"
# #57: placement since the profile started (memblock hand-over with
# madoki_v54=early), then a snapshot at the start of userspace
test -w $d/boot && echo userspace > $d/boot
test -r $d/boot && block boot.start cat $d/boot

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
test -r $d/sidetable && block sidetable.base sidetable
test -r $d/layout && block layout cat $d/layout
block bootlog sh -c "dmesg | grep -E 'madoki_v54:|pageblock side table'"

# #58: free pages and min watermark of Normal and DMA32, memory PSI totals
zn() { awk '/^Node .* zone/{z=$4} /^ +pages free/{f=$3} /^ +min /{if (z=="Normal"||z=="DMA32") printf "%s_free=%s %s_min=%s ", z, f, z, $2}' /proc/zoneinfo; }
psi() { awk '{for (i=2;i<=NF;i++) if ($i ~ /^total=/) {sub("total=","",$i); printf "psi_%s=%s ", $1, $i}}' /proc/pressure/memory 2>/dev/null; }

# 1 Hz sampler (compact): window bounds, free, Ki and resize counters
sampler() {
	n=$1
	while test -e /tmp/sampling; do
		if test -r $d/stats; then
			echo "SAMPLE t=$n oom_kill=$(awk '/^oom_kill /{print $2}' /proc/vmstat) allocstall=$(awk '/^allocstall_normal /{print $2}' /proc/vmstat) $(grep -E '^(window_blocks|soft_open|v54\.(win_start|win_end|nr_free|nr_ext|ki_hit|ki_miss|soft_ki_hit|expand_sync|expand_async|expand_reject_cost|expand_reject_type|expand_reject_max|shrink_slack|shrink_pressure|loans|unmov_in_pages|unmov_out_pages|movable_in_other|movable_in_soft|movable_in_loan|movable_in_emergency|evac_pages_before|evac_pages_after|pressure_ticks|soft_ki_pages|movable_in_soft_pcp|movable_in_soft_buddy|movable_in_bulk|soft_refill_capped|soft_pcp_returned|highatomic_unreserved|regrow_recent|unmov_fallback_zone_pages|unmov_other_zone_pages|migrated_pages|drains|outside_polluted_free|outside_live_u_blocks|shrink_hold_miss|shrink_hold_age|evac_stopped_early|ki_degraded|ki_inconsistent|pool_total|max_fit|max_nr_ext|ki_free_ops|ki_take_ops|ki_merge_left|ki_merge_right|ki_merge_both|ki_new_ext|ki_take_split|ki_absorb_pages|ki_eject_pages|ki_isolate_eject|ki_isolate_absorb|ki_spill|ki_node_short|stray_buddy|ki_last_resort_pages|expand_reject_pool|strict_alloc_bypass|strict_free_bypass)|v58\.[a-z_]+|v60\.(sync_runs|sync_blocks|sync_fail|claim_runs|claim_blocks|worker_runs|worker_blocks|worker_fail|cover_runs|cover_blocks|migrated|migrated_req|blocked|pend|queued|req_ns_sum|req_ns_max)|v61\.(near_try|near_hit|near_pages|near_claim_try|near_claim_hit|near_claim_pages|cover_pressure|shrink_hold_table|outside_table_blocks|outside_table_pages|compact_source_refused|highatomic_zone_refused)) ' $d/stats | grep -v '^v58\.loan_skip' | awk '{printf "%s=%s ", $1, $2}') avail=$(awk '/MemAvailable/{print $2}' /proc/meminfo) $(zn) $(psi)"
		else
			echo "SAMPLE t=$n oom_kill=$(awk '/^oom_kill /{print $2}' /proc/vmstat) allocstall=$(awk '/^allocstall_normal /{print $2}' /proc/vmstat) avail=$(awk '/MemAvailable/{print $2}' /proc/meminfo) $(zn) $(psi)"
		fi
		n=$((n+si))
		sleep $si
	done
	echo $n > /tmp/sample_n
}
touch /tmp/sampling
sampler 0 &
sampler_pid=$!

# ext_test and cover_test hold all of Ki and compare each extension with an
# oracle taken just before the request.  A process forked meanwhile (the
# sampler's awk, grep and sleep) makes unmovable requests of its own: they
# miss Ki and extend the window in the test's place, or put a page into the
# block the oracle counted as free.  No sampler while these tests run.
quiet() { rm -f /tmp/sampling; wait $sampler_pid; }
unquiet() {
	touch /tmp/sampling
	sampler $(cat /tmp/sample_n) &
	sampler_pid=$!
}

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
t7)
	# long very-high-pressure soak; snapshots every 180 s (unmovable wave
	# peak at odd, trough at even indices; all zones), verify every 60 s
	for m in /lib/modules/*.ko; do insmod $m && echo "insmod $m ok"; done
	dd if=/dev/zero of=/tmp/disk.img bs=1M count=192 2>/dev/null
	losetup /dev/loop0 /tmp/disk.img && mke2fs -q /dev/loop0 &&
		mkdir -p /mnt && mount -t ext4 /dev/loop0 /mnt &&
		echo "bdev ready"
	snap() {
		echo "snap $1 uptime=$(cut -d' ' -f1 /proc/uptime)"
		echo "=== BEGIN pbc.$1"
		cat /sys/kernel/debug/pbcscan/blocks
		echo "=== END"
		if test -r $d/blocks; then
			block stats.s$1 stats
			block winblocks.$1 cat $d/blocks
			block attr.$1 cat $d/window_attr
		fi
	}
	snap 0
	/bin/v54_stress soak $soak_s /dev/loop0 /mnt &
	spid=$!
	k=0
	while kill -0 $spid 2>/dev/null; do
		sleep 60
		k=$((k+1))
		test -r $d/verify && block verify.m$k verify
		test $((k % 3)) -eq 0 && snap $((k / 3))
	done
	wait $spid
	echo "soak_rc=$?"
	snap end
	umount /mnt; losetup -d /dev/loop0
	block stats.post stats
	block verify.post verify
	;;
t8)
	# #56: the Ki free list under in-kernel torture (mixed orders, tagged
	# pages, verify every second), userspace pressure, isolation and
	# profile cycles; ki_torture's result counts tag/alignment/verify errors
	tt=$d/ki_torture
	block ki.base cat $d/ki
	echo 1 > $d/oracle_every
	block tt.oracle sh -c "echo 'rand 4 60 $tt_mib 10' > $tt; echo tt_rc=\$?; cat $tt"
	echo 0 > $d/oracle_every
	block stats.oracle stats
	block verify.oracle verify
	block tt.frag sh -c "echo 'frag $tt_mib' > $tt; echo tt_rc=\$?; cat $tt"
	block ki.frag cat $d/ki
	block verify.frag verify
	/bin/v54_stress fill 50 &
	fillpid=$!
	sleep 5
	/bin/v54_stress churn $tt_s 384 64 128 > /tmp/churn.log 2>&1 &
	cpid=$!
	block tt.press sh -c "echo 'rand 4 $tt_s $tt_mib 10' > $tt; echo tt_rc=\$?; cat $tt"
	wait $cpid
	echo "churn_rc=$?"
	tail -3 /tmp/churn.log
	block stats.press stats
	block verify.press verify
	block ki.press cat $d/ki
	kill $fillpid; wait $fillpid 2>/dev/null
	block tt.iso sh -c "echo 'contig 64' > $tt; echo tt_rc=\$?; echo 'takeoff 512' > $tt; echo tt_rc=\$?; echo 'lastres 2048' > $tt; echo tt_rc=\$?; echo 'hmap 1000000' > $tt; echo tt_rc=\$?; cat $tt"
	block verify.iso verify
	# profile off/on while the torture keeps allocating and freeing
	(echo "rand 2 75 128 6" > $tt) &
	tpid=$!
	for c in 1 2 3 4 5; do
		sleep 6
		echo 0 > $d/profile
		block verify.off$c verify
		sleep 2
		echo 1 > $d/profile
		sleep 1
		block verify.on$c verify
	done
	wait $tpid
	# PCP mode (ki_strict=0): refills still best fit, frees reach Ki on drain
	echo 0 > $d/ki_strict
	block tt.pcp sh -c "echo 'rand 4 60 $tt_mib 10' > $tt; echo tt_rc=\$?; cat $tt"
	echo 1 > $d/ki_strict
	block verify.pcp verify
	block tt.final cat $tt
	block ki.post cat $d/ki
	block stats.post stats
	block verify.post verify
	;;
t9)
	# #56: memory offline with the Ki window active.  MEMORY_OFFLINE never
	# isolates a window block (has_unmovable_pages), so offlining a memory
	# block that overlaps the window must fail; blocks outside it may go
	# offline and come back online.  A Ki torture keeps the window busy.
	m=/sys/devices/system/memory
	bs=$(printf '%d' 0x$(cat $m/block_size_bytes))
	ws=$(awk '/^v54.win_start /{print $2}' $d/stats)
	we=$(awk '/^v54.win_end /{print $2}' $d/stats)
	echo "block_bytes=$bs window_pfn=$ws-$we"
	(echo "rand 2 150 128 6" > $d/ki_torture) &
	tpid=$!
	n_out=0
	for b in $m/memory*; do
		i=${b##*memory}
		test "$(cat $b/state 2>/dev/null)" = online || continue
		case "$(cat $b/valid_zones 2>/dev/null)" in *Normal*) ;; *) continue ;; esac
		s=$((i * (bs / 4096))); e=$(((i + 1) * (bs / 4096)))
		ws=$(awk '/^v54.win_start /{print $2}' $d/stats)
		we=$(awk '/^v54.win_end /{print $2}' $d/stats)
		if test $e -gt $ws && test $s -lt $we; then
			where=in
		else
			where=out
			test $n_out -lt 6 || continue
			n_out=$((n_out + 1))
		fi
		echo offline > $b/state 2>/dev/null
		rc=$?
		echo "OFFLINE memory$i pfn=$s-$e window=$ws-$we where=$where rc=$rc state=$(cat $b/state)"
		if test "$(cat $b/state)" = offline; then
			echo online_kernel > $b/state 2>/dev/null
			echo "ONLINE memory$i rc=$? state=$(cat $b/state) zones=$(cat $b/valid_zones)"
		fi
		block verify.mem$i verify
	done
	wait $tpid
	block tt.final cat $d/ki_torture
	block stats.post stats
	block verify.post verify
	;;
t10)
	# #56 re-verification soak: the t7 workload with adjustable intensity;
	# verify every 60 s; every 180 s a snapshot (pbcscan, stats, window
	# blocks, attribution, Ki tree summary); optionally the soak is paused
	# once (all workers SIGSTOPped) and CoreMark-PRO runs with the
	# certify-all command lines: per workload one -v1 verification run and
	# three -v0 performance runs, single (-c1 -w1 -c4) and best (-c<n>)
	for m in /lib/modules/*.ko; do insmod $m && echo "insmod $m ok"; done
	dd if=/dev/zero of=/tmp/disk.img bs=1M count=192 2>/dev/null
	losetup /dev/loop0 /tmp/disk.img && mke2fs -q /dev/loop0 &&
		mkdir -p /mnt && mount -t ext4 /dev/loop0 /mnt &&
		echo "bdev ready"
	snap() {
		echo "snap $1 uptime=$(cut -d' ' -f1 /proc/uptime)"
		echo "=== BEGIN pbc.$1"
		cat /sys/kernel/debug/pbcscan/blocks
		echo "=== END"
		block stats.s$1 stats
		block winblocks.$1 cat $d/blocks
		block attr.$1 cat $d/window_attr
		block ki.s$1 cat $d/ki
	}
	coremark() {
		echo "cm start uptime=$(cut -d' ' -f1 /proc/uptime) contexts=$cm_ctx"
		for ct in single best; do
			if test $ct = single; then fl="-c1 -w1 -c$cm_ctx"; else fl="-c$cm_ctx"; fi
			for w in /cm/*.exe; do
				n=$(basename $w .exe)
				echo "=== BEGIN cm.$ct.$n.verify"
				(cd /cm && $w $fl -v1)
				echo "=== END"
				for i in 1 2 3; do
					echo "=== BEGIN cm.$ct.$n.perf$i"
					(cd /cm && $w $fl -v0)
					echo "=== END"
				done
			done
		done
		echo "cm end uptime=$(cut -d' ' -f1 /proc/uptime)"
	}
	echo "t10 soak_s=$soak_s unmov_pct=$unmov_pct floor_pct=$floor_pct cm_at=$cm_at respawn=$v58_respawn ramp=$v58_ramp recl=$v58_recl"
	snap 0
	V58_RESPAWN=$v58_respawn V58_RAMP=$v58_ramp V58_RECL=$v58_recl \
		/bin/v54_stress soak $soak_s /dev/loop0 /mnt $unmov_pct $floor_pct &
	spid=$!
	k=0
	el=0
	cm_done=0
	while kill -0 $spid 2>/dev/null; do
		sleep 60
		k=$((k+1))
		el=$((el+60))
		test -r $d/verify && block verify.m$k verify
		test $((k % 3)) -eq 0 && snap $((k / 3))
		if test $cm_at -gt 0 && test $cm_done = 0 && test $el -ge $cm_at; then
			cm_done=1
			kill -USR1 $spid
			sleep 20
			snap cmpre
			block verify.cmpre verify
			coremark
			block stats.cmpost stats
			block ki.cmpost cat $d/ki
			block verify.cmpost verify
			kill -USR2 $spid
		fi
	done
	wait $spid
	echo "soak_rc=$?"
	snap end
	umount /mnt; losetup -d /dev/loop0
	block stats.post stats
	block verify.post verify
	block ki.post cat $d/ki
	;;
t11)
	# #57: cost of Ki operations in TSC cycles (ki_timing) under the
	# in-kernel torture -- the same phases on the #57 kernel and on the
	# #56 timing reference -- repeated v57_reps times
	tt=$d/ki_torture
	echo 1 > $d/ki_timing
	r=1
	while test $r -le $reps; do
		echo 0 > $d/ki_tstat
		block tt.rand$r sh -c "echo 'rand 4 $tt_s $tt_mib 10' > $tt; echo tt_rc=\$?; cat $tt"
		block tstat.rand$r cat $d/ki_tstat
		block ki.rand$r cat $d/ki
		echo 0 > $d/ki_tstat
		block tt.frag$r sh -c "echo 'frag $tt_mib' > $tt; echo tt_rc=\$?; cat $tt"
		block tstat.frag$r cat $d/ki_tstat
		r=$((r + 1))
	done
	echo 0 > $d/ki_timing
	block stats.post stats
	block verify.post verify
	;;
t12)
	# #57: profile off/on cycles (window release and re-seed) while THP
	# faults, unmovable churn, compaction and the Ki torture run; stops at
	# the first stray buddy chunk in the window
	printf 'always\n' > $t/enabled
	printf '1\n' > $t/khugepaged/defrag
	/bin/v54_stress thp 512 &
	thppid=$!
	/bin/v54_stress churn 600 384 64 128 > /tmp/churn.log 2>&1 &
	cpid=$!
	(echo "rand 2 600 128 6" > $d/ki_torture) &
	tpid=$!
	c=1
	while test $c -le ${reps:-40}; do
		echo 1 > /proc/sys/vm/compact_memory
		sleep 2
		echo 0 > $d/profile
		block verify.off$c verify
		echo 1 > $d/profile
		sleep 2
		block verify.on$c verify
		grep -q '^v54.stray_buddy [1-9]' $d/stats && break
		c=$((c + 1))
	done
	echo "t12 cycles=$c"
	kill $cpid $thppid 2>/dev/null; wait $cpid $thppid 2>/dev/null
	wait $tpid
	block stats.post stats
	block verify.post verify
	;;
t13)
	# #60: per-request extension, checked against a brute-force oracle of
	# the fewest blocks (ext_test): in-window fit, minimal and aligned
	# extensions, full evacuation, occupants, requests that cannot wait,
	# shrink.  Movable memory first fills the blocks next to the window.
	mib=$(( $(awk '/MemAvailable/{print $2}' /proc/meminfo) * v60_fill / 100 / 1024 ))
	mkdir -p /fill && mount -t tmpfs -o size=${mib}m fill /fill &&
		dd if=/dev/zero of=/fill/f bs=1M count=$mib 2>/dev/null
	echo "t13 fill_mib=$mib rc=$?"
	sleep 3
	block stats.filled stats
	block verify.filled verify
	quiet
	block ext_test sh -c "echo run > $d/ext_test; echo xt_rc=\$?; cat $d/ext_test"
	unquiet
	block stats.tested stats
	block verify.tested verify
	rm -f /fill/f; umount /fill
	sleep 5
	block stats.post stats
	block verify.post verify
	;;
t14)
	# #61: the side table across a relabel, the near-edge fallback of a
	# request that cannot wait, the cover of an unmovable page beyond the
	# edge, the evacuation of a window block that lost its unmovable
	# page, the shrinker's hold on a tail-only edge block (cover_test),
	# then compaction with movable pages inside the window.  Movable
	# memory first fills the blocks next to the window, as in t13.
	mib=$(( $(awk '/MemAvailable/{print $2}' /proc/meminfo) * v60_fill / 100 / 1024 ))
	mkdir -p /fill && mount -t tmpfs -o size=${mib}m fill /fill &&
		dd if=/dev/zero of=/fill/f bs=1M count=$mib 2>/dev/null
	echo "t14 fill_mib=$mib rc=$?"
	sleep 3
	block stats.filled stats
	block verify.filled verify
	block sidetable.filled sidetable
	quiet
	block cover_test sh -c "echo run > $d/cover_test; echo ct_rc=\$?; cat $d/cover_test"
	unquiet
	block stats.tested stats
	block verify.tested verify
	block sidetable.tested sidetable
	echo compact_setup > $d/cover_test
	echo 1 > /proc/sys/vm/compact_memory
	echo compact_check > $d/cover_test
	block cover_test.compact cat $d/cover_test
	block verify.compacted verify
	rm -f /fill/f; umount /fill
	sleep 5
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
			# what the re-enable and the first requests after it did
			# (the log starts again at every enable)
			test -r $d/ext_log && block extlog.on$c cat $d/ext_log
			block pool.on$c grep -E '^v54\.(pool_total|pool_grows|win_start|win_end|max_fit|nr_free) ' $d/stats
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
test -w $d/boot && echo end > $d/boot
test -r $d/boot && block boot.end cat $d/boot
test -r $d/resize_log && block rlog cat $d/resize_log
test -r $d/ext_log && block extlog cat $d/ext_log
test -r $d/sidetable && block sidetable.end sidetable
test -r $d/blocks && block winblocks.final cat $d/blocks
test -r $d/ki_tstat && block tstat.end cat $d/ki_tstat
test -r $d/oom && block v58oom cat $d/oom
test -r $d/ticks && block v58ticks cat $d/ticks
block vmstat grep -E '^(oom_kill|allocstall|compact_|pgmigrate_|thp_fault)' /proc/vmstat
block meminfo cat /proc/meminfo
block oom sh -c "dmesg | grep -E 'invoked oom-killer|Out of memory|Killed process|page allocation failure|BUG:|WARNING:|circular locking|inconsistent lock state|Bad page|KASAN|list_add corruption|list_del corruption|general protection|Oops|soft lockup|rcu.*stall|ki_torture' | head -40"
block dmesg_tail sh -c 'dmesg | tail -60'
block final sh -c 'echo taint=$(cat /proc/sys/kernel/tainted)'
echo "=== GUEST COMPLETE"
sync
poweroff -f
