// SPDX-License-Identifier: GPL-2.0+
/*
 * Switch the A/B slot that the Qualcomm Android bootloader (ABL) boots.
 *
 * This performs the same steps as ABL's "fastboot set_active" (SetActiveSlot()
 * in QcomModulePkg/Library/.../PartitionTableUpdate.c):
 *  - boot_<new>: highest priority, active, full retry count, not unbootable,
 *    successful flag cleared; boot_<old>: lower priority, not active
 *  - when the slot changes: swap the partition type GUIDs of every _a/_b pair,
 *    switch the UFS boot LU (XBL) and set the active flag on every partition
 *    of the new slot
 * The slot attributes live in the type-specific bits (48-63) of the GPT
 * entries of boot_a/boot_b. Every UFS LUN has its own GPT; both copies of
 * each modified GPT are rewritten.
 */

#include <blk.h>
#include <command.h>
#include <dm.h>
#include <malloc.h>
#include <memalign.h>
#include <part_efi.h>
#include <ufs.h>
#include <u-boot/crc.h>
#include <linux/errno.h>
#include <linux/string.h>

#define ATT_PRIORITY_BIT	48
#define ATT_PRIORITY		(3ULL << ATT_PRIORITY_BIT)
#define ATT_ACTIVE		(1ULL << 50)
#define ATT_RETRY_BIT		51
#define ATT_RETRY		(7ULL << ATT_RETRY_BIT)
#define ATT_SUCCESSFUL		(1ULL << 54)
#define ATT_UNBOOTABLE		(1ULL << 55)
#define MAX_PRIORITY		3

#define MAX_LUNS		8

struct lun_gpt {
	struct blk_desc *desc;
	gpt_header *hdr;
	gpt_header *bhdr;
	gpt_entry *pte;
	u32 count;
	bool dirty;
	bool backup_stale;
};

static struct lun_gpt luns[MAX_LUNS];
static int nluns;

static void entry_name(const gpt_entry *e, char *buf)
{
	int i;

	for (i = 0; i < PARTNAME_SZ; i++) {
		u16 c = e->partition_name[i];

		buf[i] = c < 0x80 ? c : '?';
		if (!c)
			break;
	}
	buf[PARTNAME_SZ] = '\0';
}

static u64 get_attr(const gpt_entry *e)
{
	return le64_to_cpu(e->attributes.raw);
}

static void set_attr(struct lun_gpt *l, gpt_entry *e, u64 attr)
{
	if (get_attr(e) == attr)
		return;
	e->attributes.raw = cpu_to_le64(attr);
	l->dirty = true;
}

static bool header_ok(gpt_header *h, struct blk_desc *desc, u64 lba)
{
	u32 size = le32_to_cpu(h->header_size);
	u32 crc = le32_to_cpu(h->header_crc32);
	bool ok;

	if (le64_to_cpu(h->signature) != GPT_HEADER_SIGNATURE_UBOOT ||
	    le64_to_cpu(h->my_lba) != lba || size < 92 || size > desc->blksz ||
	    le32_to_cpu(h->sizeof_partition_entry) != sizeof(gpt_entry))
		return false;

	h->header_crc32 = 0;
	ok = crc32(0, (const unsigned char *)h, size) == crc;
	h->header_crc32 = cpu_to_le32(crc);
	return ok;
}

static gpt_entry *read_entries(struct lun_gpt *l, gpt_header *h)
{
	struct blk_desc *desc = l->desc;
	size_t bytes = l->count * sizeof(gpt_entry);
	lbaint_t blks = DIV_ROUND_UP(bytes, desc->blksz);
	gpt_entry *pte;

	pte = memalign(ARCH_DMA_MINALIGN, blks * desc->blksz);
	if (!pte)
		return NULL;
	if (blk_dread(desc, le64_to_cpu(h->partition_entry_lba), blks, pte) !=
	    blks ||
	    crc32(0, (const unsigned char *)pte, bytes) !=
	    le32_to_cpu(h->partition_entry_array_crc32)) {
		free(pte);
		return NULL;
	}
	return pte;
}

/* The entry array must lie outside the usable area and before the backup header */
static bool entries_placed_ok(struct lun_gpt *l, gpt_header *h, bool backup)
{
	u64 lba = le64_to_cpu(h->partition_entry_lba);
	u64 end = lba + DIV_ROUND_UP(l->count * sizeof(gpt_entry),
				     l->desc->blksz);

	if (backup)
		return lba > le64_to_cpu(h->last_usable_lba) &&
		       end <= le64_to_cpu(h->my_lba);
	return lba > le64_to_cpu(h->my_lba) &&
	       end <= le64_to_cpu(h->first_usable_lba);
}

static void free_luns(void)
{
	int i;

	for (i = 0; i < nluns; i++) {
		free(luns[i].hdr);
		free(luns[i].bhdr);
		free(luns[i].pte);
	}
	memset(luns, 0, sizeof(luns));
	nluns = 0;
}

/*
 * Returns 0, -ENOENT if the LUN has no GPT, or another error if it is bad.
 * Like ABL and Linux, the primary GPT is authoritative. ABL does not always
 * keep the backup entries in sync (they can differ or fail their CRC), so a
 * stale backup is accepted and rewritten from the primary on the next write,
 * unless @strict is set to verify a write.
 */
static int load_lun(struct blk_desc *desc, struct lun_gpt *l, bool strict)
{
	gpt_entry *bpte;
	int dev = desc->devnum;

	l->desc = desc;
	l->hdr = memalign(ARCH_DMA_MINALIGN, desc->blksz);
	l->bhdr = memalign(ARCH_DMA_MINALIGN, desc->blksz);
	if (!l->hdr || !l->bhdr)
		return -ENOMEM;

	if (blk_dread(desc, GPT_PRIMARY_PARTITION_TABLE_LBA, 1, l->hdr) != 1)
		return -EIO;
	if (le64_to_cpu(l->hdr->signature) != GPT_HEADER_SIGNATURE_UBOOT)
		return -ENOENT;
	if (!header_ok(l->hdr, desc, GPT_PRIMARY_PARTITION_TABLE_LBA)) {
		printf("scsi %d: bad primary GPT header\n", dev);
		return -EINVAL;
	}
	l->count = le32_to_cpu(l->hdr->num_partition_entries);
	if (!entries_placed_ok(l, l->hdr, false)) {
		printf("scsi %d: bad primary GPT layout\n", dev);
		return -EINVAL;
	}

	if (blk_dread(desc, le64_to_cpu(l->hdr->alternate_lba), 1,
		      l->bhdr) != 1 ||
	    !header_ok(l->bhdr, desc, le64_to_cpu(l->hdr->alternate_lba)) ||
	    le32_to_cpu(l->bhdr->num_partition_entries) != l->count ||
	    le64_to_cpu(l->bhdr->alternate_lba) !=
	    GPT_PRIMARY_PARTITION_TABLE_LBA ||
	    !entries_placed_ok(l, l->bhdr, true)) {
		printf("scsi %d: bad backup GPT header\n", dev);
		return -EINVAL;
	}

	l->pte = read_entries(l, l->hdr);
	if (!l->pte) {
		printf("scsi %d: bad primary GPT entries\n", dev);
		return -EINVAL;
	}

	bpte = read_entries(l, l->bhdr);
	l->backup_stale = !bpte ||
		memcmp(bpte, l->pte, l->count * sizeof(gpt_entry));
	free(bpte);
	if (strict && l->backup_stale) {
		printf("scsi %d: backup GPT does not match the primary\n", dev);
		return -EINVAL;
	}

	return 0;
}

static int load_all(void)
{
	int max = blk_find_max_devnum(UCLASS_SCSI);
	int i, ret;

	free_luns();
	for (i = 0; i <= max && nluns < MAX_LUNS; i++) {
		struct blk_desc *desc = blk_get_devnum_by_uclass_id(UCLASS_SCSI, i);

		if (!desc || !desc->lba)
			continue;
		ret = load_lun(desc, &luns[nluns], false);
		if (ret == -ENOENT) {
			free(luns[nluns].hdr);
			free(luns[nluns].bhdr);
			memset(&luns[nluns], 0, sizeof(luns[nluns]));
			continue;
		}
		nluns++;
		if (ret) {
			free_luns();
			return ret;
		}
	}
	if (!nluns) {
		printf("No GPT found; run \"scsi scan\" first\n");
		return -ENODEV;
	}
	return 0;
}

static int write_header(struct lun_gpt *l, gpt_header *h, u32 pte_crc)
{
	struct blk_desc *desc = l->desc;
	lbaint_t blks = DIV_ROUND_UP(l->count * sizeof(gpt_entry), desc->blksz);

	h->partition_entry_array_crc32 = cpu_to_le32(pte_crc);
	h->header_crc32 = 0;
	h->header_crc32 = cpu_to_le32(crc32(0, (const unsigned char *)h,
					    le32_to_cpu(h->header_size)));

	if (blk_dwrite(desc, le64_to_cpu(h->partition_entry_lba), blks,
		       l->pte) != blks ||
	    blk_dwrite(desc, le64_to_cpu(h->my_lba), 1, h) != 1)
		return -EIO;
	return 0;
}

static int write_dirty(void)
{
	int i;

	for (i = 0; i < nluns; i++) {
		struct lun_gpt *l = &luns[i];
		struct lun_gpt check = {};
		u32 crc;
		int ret;

		if (!l->dirty)
			continue;
		crc = crc32(0, (const unsigned char *)l->pte,
			    l->count * sizeof(gpt_entry));
		if (write_header(l, l->hdr, crc) ||
		    write_header(l, l->bhdr, crc)) {
			printf("scsi %d: GPT write failed\n", l->desc->devnum);
			return -EIO;
		}
		l->dirty = false;
		l->backup_stale = false;

		ret = load_lun(l->desc, &check, true);
		if (!ret && (check.count != l->count ||
			     memcmp(check.pte, l->pte, l->count * sizeof(gpt_entry))))
			ret = -EIO;
		free(check.hdr);
		free(check.bhdr);
		free(check.pte);
		if (ret) {
			printf("scsi %d: GPT verification after write failed\n",
			       l->desc->devnum);
			return -EIO;
		}
	}
	return 0;
}

static gpt_entry *find_part(const char *name, struct lun_gpt **lp)
{
	char buf[PARTNAME_SZ + 1];
	int i;
	u32 j;

	for (i = 0; i < nluns; i++) {
		for (j = 0; j < luns[i].count; j++) {
			entry_name(&luns[i].pte[j], buf);
			if (!strcmp(buf, name)) {
				if (lp)
					*lp = &luns[i];
				return &luns[i].pte[j];
			}
		}
	}
	return NULL;
}

static gpt_entry *boot_part(char slot, struct lun_gpt **lp)
{
	char name[] = "boot_x";

	name[5] = slot;
	return find_part(name, lp);
}

/* Like ABL's GetActiveSlot(): the active boot slot with the highest priority */
static char active_slot(void)
{
	const char slots[] = { 'a', 'b' };
	u64 best = 0;
	char found = 0;
	int i;

	for (i = 0; i < ARRAY_SIZE(slots); i++) {
		gpt_entry *e = boot_part(slots[i], NULL);
		u64 prio;

		if (!e)
			return 0;
		prio = (get_attr(e) & ATT_PRIORITY) >> ATT_PRIORITY_BIT;
		if ((get_attr(e) & ATT_ACTIVE) && prio > best) {
			best = prio;
			found = slots[i];
		}
	}
	return found;
}

/* Swap the type GUIDs of all <name>_a/<name>_b pairs (ABL SwitchPtnSlots()) */
static void swap_slot_guids(void)
{
	char name[PARTNAME_SZ + 1];
	int i;
	u32 j;

	for (i = 0; i < nluns; i++) {
		for (j = 0; j < luns[i].count; j++) {
			gpt_entry *ea = &luns[i].pte[j];
			struct lun_gpt *lb;
			gpt_entry *eb;
			efi_guid_t tmp;
			size_t len;

			entry_name(ea, name);
			len = strlen(name);
			if (len < 3 || strcmp(name + len - 2, "_a"))
				continue;
			name[len - 1] = 'b';
			eb = find_part(name, &lb);
			if (!eb)
				continue;

			tmp = ea->partition_type_guid;
			ea->partition_type_guid = eb->partition_type_guid;
			eb->partition_type_guid = tmp;
			luns[i].dirty = true;
			lb->dirty = true;
		}
	}
}

/* Set the active flag on the partitions of the new slot only (MarkPtnActive()) */
static void mark_slot_active(char slot)
{
	char name[PARTNAME_SZ + 1];
	int i;
	u32 j;

	for (i = 0; i < nluns; i++) {
		for (j = 0; j < luns[i].count; j++) {
			gpt_entry *e = &luns[i].pte[j];
			size_t len;

			entry_name(e, name);
			if (!name[0])
				continue;
			len = strlen(name);
			if (len >= 2 && name[len - 2] == '_' && name[len - 1] == slot)
				set_attr(&luns[i], e, get_attr(e) | ATT_ACTIVE);
			else
				set_attr(&luns[i], e, get_attr(e) & ~ATT_ACTIVE);
		}
	}
}

static int get_ufs(struct udevice **dev)
{
	int ret = uclass_first_device_err(UCLASS_UFS, dev);

	if (ret)
		printf("No UFS device (%d)\n", ret);
	return ret;
}

/* Make the UFS boot LU (which XBL copy runs) match the slot */
static int sync_boot_lun(char slot)
{
	struct udevice *ufs;
	u32 lun, want;
	int ret;

	ret = get_ufs(&ufs);
	if (ret)
		return ret;
	ret = ufs_get_boot_lun(ufs, &lun);
	if (ret) {
		printf("Reading the UFS boot LU failed (%d)\n", ret);
		return ret;
	}
	/* Like ABL, only switch between Boot LU A (1) and Boot LU B (2) */
	if (lun != 1 && lun != 2)
		return 0;
	want = slot == 'a' ? 1 : 2;
	if (lun == want)
		return 0;

	printf("Switching the UFS boot LU from %u to %u\n", lun, want);
	ret = ufs_set_boot_lun(ufs, want);
	if (ret)
		printf("Writing the UFS boot LU failed (%d)\n", ret);
	return ret;
}

static void print_slot(char slot)
{
	gpt_entry *e = boot_part(slot, NULL);
	u64 a;

	if (!e)
		return;
	a = get_attr(e);
	printf("slot %c: priority %llu, active %d, retries %llu, successful %d, unbootable %d\n",
	       slot, (a & ATT_PRIORITY) >> ATT_PRIORITY_BIT, !!(a & ATT_ACTIVE),
	       (a & ATT_RETRY) >> ATT_RETRY_BIT, !!(a & ATT_SUCCESSFUL),
	       !!(a & ATT_UNBOOTABLE));
}

static int do_status(void)
{
	struct udevice *ufs;
	char cur = active_slot();
	u32 lun;
	int i;

	printf("current slot: %c\n", cur ? cur : '?');
	print_slot('a');
	print_slot('b');
	if (!get_ufs(&ufs) && !ufs_get_boot_lun(ufs, &lun))
		printf("UFS boot LU: %u\n", lun);
	for (i = 0; i < nluns; i++)
		if (luns[i].backup_stale)
			printf("scsi %d: backup GPT is stale, the next change rewrites it\n",
			       luns[i].desc->devnum);
	return 0;
}

static int do_set_active(char slot)
{
	char cur = active_slot();
	char other = slot == 'a' ? 'b' : 'a';
	struct lun_gpt *ln, *lo;
	gpt_entry *en = boot_part(slot, &ln);
	gpt_entry *eo = boot_part(other, &lo);
	u64 a;

	if (!en || !eo) {
		printf("boot_a/boot_b not found\n");
		return -ENOENT;
	}

	a = get_attr(en);
	a |= ATT_PRIORITY | ATT_ACTIVE | ATT_RETRY;
	a &= ~(ATT_UNBOOTABLE | ATT_SUCCESSFUL);
	set_attr(ln, en, a);

	a = get_attr(eo) & ~(ATT_PRIORITY | ATT_ACTIVE);
	a |= (u64)(MAX_PRIORITY - 1) << ATT_PRIORITY_BIT;
	set_attr(lo, eo, a);

	if (cur != slot) {
		swap_slot_guids();
		mark_slot_active(slot);
	}

	if (write_dirty())
		return -EIO;

	if (sync_boot_lun(slot)) {
		printf("WARNING: the GPT selects slot %c but the UFS boot LU was not switched\n",
		       slot);
		return -EIO;
	}

	printf("Active slot: %c\n", slot);
	return 0;
}

static int do_mark_successful(void)
{
	struct lun_gpt *l;
	char cur = active_slot();
	gpt_entry *e;

	if (!cur) {
		printf("No active slot\n");
		return -ENOENT;
	}
	e = boot_part(cur, &l);
	set_attr(l, e, (get_attr(e) | ATT_SUCCESSFUL) & ~ATT_UNBOOTABLE);
	if (!l->dirty)
		return 0;
	printf("Marking slot %c successful\n", cur);
	return write_dirty();
}

static int do_abslot(struct cmd_tbl *cmdtp, int flag, int argc,
		     char *const argv[])
{
	char slot;
	int ret;

	if (argc < 2)
		return CMD_RET_USAGE;

	if (!strcmp(argv[1], "set_active")) {
		if (argc != 3)
			return CMD_RET_USAGE;
	} else if (argc != 2) {
		return CMD_RET_USAGE;
	}

	ret = load_all();
	if (ret)
		return CMD_RET_FAILURE;

	if (!strcmp(argv[1], "status")) {
		ret = do_status();
	} else if (!strcmp(argv[1], "mark_successful")) {
		ret = do_mark_successful();
	} else if (!strcmp(argv[1], "set_active")) {
		if (!strcmp(argv[2], "other")) {
			slot = active_slot() == 'a' ? 'b' : 'a';
		} else if (!strcmp(argv[2], "a") || !strcmp(argv[2], "b")) {
			slot = argv[2][0];
		} else {
			free_luns();
			return CMD_RET_USAGE;
		}
		ret = do_set_active(slot);
	} else {
		free_luns();
		return CMD_RET_USAGE;
	}

	free_luns();
	return ret ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(abslot, 3, 0, do_abslot,
	   "Qualcomm ABL A/B slot control",
	   "status - show the slot attributes and the UFS boot LU\n"
	   "abslot set_active <a|b|other> - make ABL boot that slot next\n"
	   "abslot mark_successful - mark the current slot as booted successfully"
);
