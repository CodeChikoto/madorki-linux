// SPDX-License-Identifier: GPL-2.0
/*
 * pbcscan - read-only pageblock content scanner (measurement only)
 *
 * The same source file is built as an in-tree module for every kernel in a
 * comparison (upstream baseline and Madoki candidate), so both sides are
 * measured by identical classification rules and the same collection path.
 * It does not depend on Madoki state and changes no allocator behaviour.
 *
 * Reading /sys/kernel/debug/pbcscan/blocks walks every PFN of every populated
 * zone without taking zone->lock and prints one line per pageblock:
 *
 *   zone pb start_pfn label present U R M F Z X <fine class counts...>
 *
 * label   pageblock migratetype label (from the pageblock bitmap); this is
 *         reported separately and is NOT used to classify page contents.
 * U       unmovable content: unreclaimable slab, page tables, reserved,
 *         other allocated kernel pages (vmalloc, pipe buffers, stacks, ...)
 * R       reclaimable slab (caches with SLAB_RECLAIM_ACCOUNT)
 * M       LRU anon/file without a detected DMA pin, non-LRU movable_ops
 *         pages, hugetlb, and anon/file folios temporarily off the LRU
 * F       free in the buddy allocator (or, on a Madoki kernel, in the Ki
 *         free list that holds the window's free pages)
 * Z       refcount-zero pages that are not buddy pages or compound tails:
 *         per-cpu list pages, pages in transit, or trailing pages of
 *         non-compound high-order kernel allocations.  Not attributed to
 *         movable or unmovable.
 * X       unknown mobility: DMA-pinned LRU pages, offline pages, and reads
 *         that raced with a state change.  A pinned page is not called M.
 *
 * The walk is not atomic: counts are a snapshot taken over the scan time
 * reported in the header, and concurrent allocation can move pages between
 * classes.  Slab cache flags are read with copy_from_kernel_nofault() so a
 * page freed mid-read cannot fault the scan.
 */
#include <linux/debugfs.h>
#include <linux/hugetlb.h>
#include <linux/ktime.h>
#include <linux/memory_hotplug.h>
#include <linux/migrate.h>
#include <linux/mm.h>
#include <linux/mmzone.h>
#include <linux/module.h>
#include <linux/nodemask.h>
#include <linux/pageblock-flags.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include <linux/utsname.h>
#include <linux/vmalloc.h>

#include "internal.h"
#include "slab.h"

#define PBCSCAN_VERSION "3"

enum pbc_class {
	PBC_BUDDY,
	PBC_UNOWNED,
	PBC_LRU_ANON,
	PBC_LRU_FILE,
	PBC_LRU_PINNED,
	PBC_MOVABLE_OPS,
	PBC_HUGETLB,
	PBC_MAPPED_NONLRU,
	PBC_SLAB_RECL,
	PBC_SLAB_UNRECL,
	PBC_PGTABLE,
	PBC_RESERVED,
	PBC_KERNEL_OTHER,
	PBC_OFFLINE,
	PBC_RACE,
	PBC_ABSENT,
	NR_PBC
};

static const char * const pbc_names[NR_PBC] = {
	"buddy", "unowned", "lru_anon", "lru_file", "lru_pinned",
	"movable_ops", "hugetlb", "mapped_nonlru", "slab_recl",
	"slab_unrecl", "pgtable", "reserved", "kernel_other", "offline",
	"race", "absent",
};

/* Coarse class of each fine class: U R M F Z X, or '-' (not a page). */
static const char pbc_coarse[NR_PBC] = {
	'F', 'Z', 'M', 'M', 'X', 'M', 'M', 'M', 'R', 'U', 'U', 'U', 'U',
	'X', 'X', '-',
};

struct pbc_block {
	u16 n[NR_PBC];
};

static struct dentry *pbc_dir;

static int pbc_label(unsigned long pfn)
{
	struct mem_section *ms = __pfn_to_section(pfn);
	unsigned long *bitmap, bitidx, word;

	if (!ms || !ms->usage)
		return -1;
	bitmap = ms->usage->pageblock_flags;
	bitidx = ((pfn & (PAGES_PER_SECTION - 1)) >> pageblock_order) *
		 NR_PAGEBLOCK_BITS;
	word = READ_ONCE(bitmap[bitidx / BITS_PER_LONG]);
	return (word >> (bitidx & (BITS_PER_LONG - 1))) & MIGRATETYPE_MASK;
}

static enum pbc_class pbc_slab_class(struct page *head)
{
	struct kmem_cache *cache = READ_ONCE(((struct slab *)head)->slab_cache);
	slab_flags_t flags;

	if (!cache || copy_from_kernel_nofault(&flags, &cache->flags,
					       sizeof(flags)))
		return PBC_RACE;
	if (!PageSlab(head))
		return PBC_RACE;
	return (flags & SLAB_RECLAIM_ACCOUNT) ? PBC_SLAB_RECL :
						PBC_SLAB_UNRECL;
}

/* Classify one allocated (non-buddy) page by its observed contents. */
static enum pbc_class pbc_classify(struct page *page)
{
	struct page *head = compound_head(page);
	struct folio *folio = (struct folio *)head;

	if (PageOffline(page))
		return PBC_OFFLINE;
	if (PageTable(page))
		return PBC_PGTABLE;
	if (PageSlab(head))
		return pbc_slab_class(head);
	if (PageReserved(page))
		return PBC_RESERVED;
	if (head != page && !PageHead(head))
		return PBC_RACE;
	if (folio_test_hugetlb(folio))
		return PBC_HUGETLB;
	if (PageLRU(head)) {
		if (folio_maybe_dma_pinned(folio))
			return PBC_LRU_PINNED;
		return PageAnon(head) ? PBC_LRU_ANON : PBC_LRU_FILE;
	}
	if (__PageMovable(head))
		return PBC_MOVABLE_OPS;
	if (!page_ref_count(head))
		return PBC_UNOWNED;
	if (READ_ONCE(head->mapping))
		return PBC_MAPPED_NONLRU;
	return PBC_KERNEL_OTHER;
}

static unsigned long pbc_zone_blocks(struct zone *zone, unsigned long *base)
{
	*base = pageblock_start_pfn(zone->zone_start_pfn);
	return DIV_ROUND_UP(zone_end_pfn(zone) - *base, pageblock_nr_pages);
}

static void pbc_add(struct pbc_block *blk, unsigned long base,
		    unsigned long pfn, unsigned long nr, enum pbc_class c,
		    unsigned long nr_blocks)
{
	while (nr) {
		unsigned long idx = (pfn - base) >> pageblock_order;
		unsigned long take = min(nr, pageblock_end_pfn(pfn) - pfn);

		if (idx >= nr_blocks)
			return;
		blk[idx].n[c] += take;
		pfn += take;
		nr -= take;
	}
}

static void pbc_scan_zone(struct zone *zone, struct pbc_block *blk,
			  unsigned long base, unsigned long nr_blocks)
{
	unsigned long pfn = zone->zone_start_pfn, end = zone_end_pfn(zone);
	unsigned long start;

	/* Pages of the first pageblock below zone_start_pfn are absent. */
	for (start = base; start < pfn; start++)
		pbc_add(blk, base, start, 1, PBC_ABSENT, nr_blocks);

	while (pfn < end) {
		struct page *page = pfn_to_online_page(pfn);

		if (!(pfn & (pageblock_nr_pages - 1)))
			cond_resched();
		if (!page || page_zone(page) != zone) {
			pbc_add(blk, base, pfn, 1, PBC_ABSENT, nr_blocks);
			pfn++;
			continue;
		}
#ifdef CONFIG_MADOKI
		if (PageKi(page)) {
			pbc_add(blk, base, pfn, 1, PBC_BUDDY, nr_blocks);
			pfn++;
			continue;
		}
#endif
		if (PageBuddy(page)) {
			unsigned long order = buddy_order_unsafe(page);

			if (order <= MAX_PAGE_ORDER &&
			    IS_ALIGNED(pfn, 1UL << order) &&
			    pfn + (1UL << order) <= end) {
				pbc_add(blk, base, pfn, 1UL << order,
					PBC_BUDDY, nr_blocks);
				pfn += 1UL << order;
				continue;
			}
			pbc_add(blk, base, pfn, 1, PBC_RACE, nr_blocks);
			pfn++;
			continue;
		}
		pbc_add(blk, base, pfn, 1, pbc_classify(page), nr_blocks);
		pfn++;
	}
	/* Pages of the last pageblock beyond zone_end_pfn are absent. */
	for (start = end; start < base + nr_blocks * pageblock_nr_pages; start++)
		pbc_add(blk, base, start, 1, PBC_ABSENT, nr_blocks);
}

static unsigned long pbc_total_blocks(void)
{
	unsigned long total = 0, base;
	int nid, z;

	for_each_online_node(nid)
		for (z = 0; z < MAX_NR_ZONES; z++) {
			struct zone *zone = &NODE_DATA(nid)->node_zones[z];

			if (populated_zone(zone))
				total += pbc_zone_blocks(zone, &base);
		}
	return total;
}

static void pbc_print_zone(struct seq_file *m, int nid, struct zone *zone,
			   struct pbc_block *blk, unsigned long base,
			   unsigned long nr_blocks)
{
	unsigned long i;
	int c;

	for (i = 0; i < nr_blocks; i++) {
		unsigned int co[6] = {};	/* U R M F Z X */
		unsigned int present = 0;
		unsigned long pfn = base + i * pageblock_nr_pages;

		for (c = 0; c < NR_PBC; c++) {
			const char *p = strchr("URMFZX", pbc_coarse[c]);

			if (pbc_coarse[c] == '-')
				continue;
			present += blk[i].n[c];
			if (p)
				co[p - "URMFZX"] += blk[i].n[c];
		}
		seq_printf(m, "%d:%s %lu %lu %d %u %u %u %u %u %u %u",
			   nid, zone->name, i, pfn, pbc_label(pfn), present,
			   co[0], co[1], co[2], co[3], co[4], co[5]);
		for (c = 0; c < NR_PBC; c++)
			seq_printf(m, " %u", blk[i].n[c]);
		seq_putc(m, '\n');
	}
}

static int pbc_blocks_show(struct seq_file *m, void *v)
{
	unsigned long base, nr_blocks;
	u64 t0, t_scan = 0;
	int nid, z, c;

	seq_printf(m, "# pbcscan version=%s release=%s pageblock_order=%u "
		   "pageblock_pages=%lu total_blocks=%lu\n", PBCSCAN_VERSION,
		   init_utsname()->release, pageblock_order,
		   (unsigned long)pageblock_nr_pages, pbc_total_blocks());
	seq_puts(m, "# columns: zone pb start_pfn label present U R M F Z X");
	for (c = 0; c < NR_PBC; c++)
		seq_printf(m, " %s", pbc_names[c]);
	seq_putc(m, '\n');

	for_each_online_node(nid) {
		for (z = 0; z < MAX_NR_ZONES; z++) {
			struct zone *zone = &NODE_DATA(nid)->node_zones[z];
			struct pbc_block *blk;

			if (!populated_zone(zone))
				continue;
			nr_blocks = pbc_zone_blocks(zone, &base);
			blk = vzalloc(array_size(nr_blocks, sizeof(*blk)));
			if (!blk)
				return -ENOMEM;
			t0 = ktime_get_ns();
			pbc_scan_zone(zone, blk, base, nr_blocks);
			t_scan += ktime_get_ns() - t0;
			pbc_print_zone(m, nid, zone, blk, base, nr_blocks);
			vfree(blk);
		}
	}
	seq_printf(m, "# scan_ns=%llu\n", t_scan);
	return 0;
}

static int pbc_blocks_open(struct inode *inode, struct file *file)
{
	size_t size = pbc_total_blocks() * (48 + NR_PBC * 5 + 40) + 4096;

	return single_open_size(file, pbc_blocks_show, NULL, size);
}

static const struct file_operations pbc_blocks_fops = {
	.owner		= THIS_MODULE,
	.open		= pbc_blocks_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
};

static int __init pbcscan_init(void)
{
	pbc_dir = debugfs_create_dir("pbcscan", NULL);
	debugfs_create_file("blocks", 0400, pbc_dir, NULL, &pbc_blocks_fops);
	return 0;
}

static void __exit pbcscan_exit(void)
{
	debugfs_remove_recursive(pbc_dir);
}

module_init(pbcscan_init);
module_exit(pbcscan_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Read-only pageblock content scanner (measurement only)");
MODULE_VERSION(PBCSCAN_VERSION);
