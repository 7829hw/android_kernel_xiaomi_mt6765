// SPDX-License-Identifier: GPL-2.0
/*
 * Bring-up aid for the Redmi 6 (cereus) spike kernel.
 *
 * The stock bootloader copies the pstore console into the expdb partition
 * only when the previous boot ended in a watchdog/panic reset.  A clean
 * reboot or a hang leaves nothing that can be read back without a working
 * system.  These knobs turn both cases into a panic, or into a warm
 * reboot to recovery mode, where an adb-enabled recovery can read the
 * pstore console of the failed boot:
 *
 *   cereus_spike_debug.reboot_panic=1     panic instead of restarting/powering off
 *   cereus_spike_debug.panic_after=N      panic N seconds after this initcall
 *   cereus_spike_debug.redirect_reboot=1  restart/power off becomes "reboot recovery"
 *   cereus_spike_debug.rescue_after=N     "reboot recovery" N seconds after this initcall
 *   cereus_spike_debug.log_to_expdb=N     every N seconds, write the newest 1 MiB of
 *                                         the kernel log to the expdb partition at
 *                                         16 MiB (survives a cold reset after a hang)
 *   cereus_spike_debug.trace_exec=1       log every exec and every process exit with
 *                                         a non-zero status (user space log stand-in),
 *                                         and the bionic "abort message" of every
 *                                         process that gets SIGABRT
 *   cereus_spike_debug.arm_recovery=1     as soon as this initcall runs, write the
 *                                         "boot-recovery" BCB and set the recovery
 *                                         reboot mode, so that any later reset of this
 *                                         boot (panic, watchdog, restart) ends in
 *                                         recovery with the pstore console kept
 *   cereus_spike_debug.oops_continue=1    do not panic on an oops in a kernel thread,
 *                                         so the boot goes on to adb and the rescue
 *                                         timer (overrides CONFIG_PANIC_ON_OOPS; it is
 *                                         applied while the command line is parsed,
 *                                         before any initcall)
 *
 * All are off by default.  The log record starts with a 512-byte header:
 * "SPKLOG01", then little-endian u32 sequence number and u32 text length.
 */

#define pr_fmt(fmt) "cereus_spike_debug: " fmt

#include <linux/bio.h>
#include <linux/blkdev.h>
#include <linux/genhd.h>
#include <linux/gfp.h>
#include <linux/init.h>
#include <linux/kmsg_dump.h>
#include <linux/mfd/syscon.h>
#include <linux/mm.h>
#include <linux/sizes.h>
#include <linux/kernel.h>
#include <linux/moduleparam.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/binfmts.h>
#include <linux/sched.h>
#include <trace/events/sched.h>
#include <trace/events/signal.h>
#include <linux/slab.h>
#include <linux/task_work.h>
#include <linux/uaccess.h>
#include <linux/reboot.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#include <asm/unaligned.h>

static bool reboot_panic;
module_param(reboot_panic, bool, 0644);
MODULE_PARM_DESC(reboot_panic, "panic instead of restart/power off");

static unsigned int panic_after;
module_param(panic_after, uint, 0644);
MODULE_PARM_DESC(panic_after, "panic this many seconds after boot (0: off)");

static bool redirect_reboot;
module_param(redirect_reboot, bool, 0644);
MODULE_PARM_DESC(redirect_reboot, "turn restart/power off into reboot to recovery");

static unsigned int rescue_after;
module_param(rescue_after, uint, 0644);
MODULE_PARM_DESC(rescue_after, "reboot to recovery this many seconds after boot (0: off)");

static unsigned int log_to_expdb;
module_param(log_to_expdb, uint, 0644);
MODULE_PARM_DESC(log_to_expdb, "write the kernel log to expdb every N seconds (0: off)");

static int oops_continue_set(const char *val, const struct kernel_param *kp)
{
	bool on;
	int ret = kstrtobool(val, &on);

	if (ret)
		return ret;
	if (on)
		panic_on_oops = 0;
	return 0;
}

static const struct kernel_param_ops oops_continue_ops = {
	.set = oops_continue_set,
};
module_param_cb(oops_continue, &oops_continue_ops, NULL, 0200);
MODULE_PARM_DESC(oops_continue, "do not panic on oops (sets panic_on_oops to 0)");

#define SPKLOG_OFFSET	SZ_16M
#define SPKLOG_SIZE	SZ_1M
#define SPKLOG_HDR	512

static struct block_device *spklog_bdev;
static void *spklog_buf;
static u32 spklog_seq;

static struct block_device *spklog_find_part(const char *name)
{
	struct class_dev_iter iter;
	struct block_device *bdev = NULL;
	struct device *dev;

	class_dev_iter_init(&iter, &block_class, NULL, &part_type);
	while ((dev = class_dev_iter_next(&iter))) {
		struct hd_struct *part = dev_to_part(dev);

		if (part->info && !strcmp(part->info->volname, name)) {
			bdev = bdget(part_devt(part));
			break;
		}
	}
	class_dev_iter_exit(&iter);
	return bdev;
}

static int spike_write_pages(struct block_device *bdev, sector_t sector,
			     void *buf, size_t size)
{
	struct bio *bio;
	unsigned int i;
	int ret;

	bio = bio_alloc(GFP_KERNEL, size >> PAGE_SHIFT);
	if (!bio)
		return -ENOMEM;
	bio_set_dev(bio, bdev);
	bio->bi_iter.bi_sector = sector;
	bio->bi_opf = REQ_OP_WRITE | REQ_SYNC | REQ_FUA;
	for (i = 0; i < size >> PAGE_SHIFT; i++)
		bio_add_page(bio, virt_to_page(buf + i * PAGE_SIZE),
			     PAGE_SIZE, 0);
	ret = submit_bio_wait(bio);
	bio_put(bio);
	return ret;
}

static int spklog_write(void)
{
	struct kmsg_dumper dumper = { .active = true };
	size_t len = 0;

	memset(spklog_buf, 0, SPKLOG_SIZE);
	kmsg_dump_rewind(&dumper);
	kmsg_dump_get_buffer(&dumper, false, spklog_buf + SPKLOG_HDR,
			     SPKLOG_SIZE - SPKLOG_HDR, &len);
	memcpy(spklog_buf, "SPKLOG01", 8);
	put_unaligned_le32(++spklog_seq, spklog_buf + 8);
	put_unaligned_le32(len, spklog_buf + 12);
	return spike_write_pages(spklog_bdev, SPKLOG_OFFSET >> 9, spklog_buf,
				 SPKLOG_SIZE);
}

static void spklog_fn(struct work_struct *work);
static DECLARE_DELAYED_WORK(spklog_work, spklog_fn);

static void spklog_fn(struct work_struct *work)
{
	int ret;

	if (!spklog_bdev) {
		struct block_device *bdev = spklog_find_part("expdb");

		if (!bdev)
			goto again;
		if (blkdev_get(bdev, FMODE_READ | FMODE_WRITE, NULL))
			goto again;
		if (i_size_read(bdev->bd_inode) < SPKLOG_OFFSET + SPKLOG_SIZE) {
			pr_err("expdb too small, log_to_expdb off\n");
			blkdev_put(bdev, FMODE_READ | FMODE_WRITE);
			return;
		}
		spklog_bdev = bdev;
		pr_info("logging to expdb at %#x every %us\n", SPKLOG_OFFSET,
			log_to_expdb);
	}
	ret = spklog_write();
	if (ret)
		pr_err("expdb log write failed: %d\n", ret);
again:
	queue_delayed_work(system_unbound_wq, &spklog_work, log_to_expdb * HZ);
}

/*
 * Record "recovery" the way the syscon-reboot-mode driver does, write the
 * bootloader message, and restart
 * at once with machine_restart("recovery"), which passes the command to the
 * restart handlers.  kernel_restart() is not used because device_shutdown() hangs on
 * this kernel in normal boot mode; the bootloader only needs the mode.
 */
static void spklog_flush_now(void)
{
	if (spklog_bdev && spklog_buf)
		spklog_write();
}

/*
 * The bootloader boots recovery when the misc ("para") partition holds an
 * Android bootloader message with command "boot-recovery".
 */
static void spike_write_bcb_recovery(void)
{
	struct block_device *bdev;
	void *page;
	int ret;

	bdev = spklog_find_part("para");
	if (!bdev) {
		pr_emerg("no para partition\n");
		return;
	}
	page = (void *)get_zeroed_page(GFP_KERNEL);
	if (!page)
		goto out;
	ret = blkdev_get(bdev, FMODE_READ | FMODE_WRITE, NULL);
	if (ret) {
		free_page((unsigned long)page);
		pr_emerg("cannot open para: %d\n", ret);
		return;
	}
	strcpy(page, "boot-recovery");
	ret = spike_write_pages(bdev, 0, page, PAGE_SIZE);
	pr_emerg("BCB boot-recovery written: %d\n", ret);
	blkdev_put(bdev, FMODE_READ | FMODE_WRITE);
	free_page((unsigned long)page);
	return;
out:
	bdput(bdev);
}

static void spike_set_reboot_mode_recovery(void)
{
	struct device_node *np;
	struct regmap *map = NULL;
	u32 offset, mask, mode;

	np = of_find_compatible_node(NULL, NULL, "syscon-reboot-mode");
	if (np && np->parent &&
	    !of_property_read_u32(np, "offset", &offset) &&
	    !of_property_read_u32(np, "mask", &mask) &&
	    !of_property_read_u32(np, "mode-recovery", &mode))
		map = syscon_node_to_regmap(np->parent);
	of_node_put(np);
	if (IS_ERR_OR_NULL(map))
		pr_emerg("no reboot-mode register, plain restart\n");
	else
		regmap_update_bits(map, offset, mask, mode);
}

static void spike_restart_recovery(const char *why)
{
	pr_emerg("%s: restarting to recovery\n", why);
	spike_set_reboot_mode_recovery();
	spike_write_bcb_recovery();
	spklog_flush_now();
	machine_restart("recovery");
}

static bool arm_recovery;
module_param(arm_recovery, bool, 0444);
MODULE_PARM_DESC(arm_recovery, "make any later reset of this boot end in recovery");

static bool trace_exec;
module_param(trace_exec, bool, 0444);
MODULE_PARM_DESC(trace_exec, "log exec and failing exits");

static void spike_exec_probe(void *data, struct task_struct *p, pid_t old_pid,
			     struct linux_binprm *bprm)
{
	pr_info("exec %d %s (ppid %d)\n", task_pid_nr(p), bprm->filename,
		task_ppid_nr(p));
}

static void spike_exit_probe(void *data, struct task_struct *p)
{
	if (thread_group_leader(p) && p->exit_code)
		pr_info("exit %d %s status 0x%x\n", task_pid_nr(p), p->comm,
			p->exit_code);
}

/*
 * bionic keeps the abort reason in an anonymous mapping named
 * "abort message".  The probe runs in signal_generate (atomic), so the
 * read is deferred to task_work, which the target runs in its own context
 * from get_signal() before the signal is delivered.
 */
static void spike_abort_fn(struct callback_head *cb)
{
	struct mm_struct *mm = current->mm;
	struct vm_area_struct *vma;
	unsigned long start[8];
	const char __user *uname[8];
	char name[16], *msg;
	int n = 0, i, j, k;

	kfree(cb);
	if (!mm)
		return;
	mmap_read_lock(mm);
	for (vma = mm->mmap; vma && n < 8; vma = vma->vm_next) {
		if (vma->vm_file || !vma->anon_name)
			continue;
		start[n] = vma->vm_start;
		uname[n] = vma->anon_name;
		n++;
	}
	mmap_read_unlock(mm);

	msg = kmalloc(2048, GFP_KERNEL);
	if (!msg)
		return;
	for (i = 0; i < n; i++) {
		memset(name, 0, sizeof(name));
		if (copy_from_user(name, uname[i], sizeof(name) - 1) ||
		    strcmp(name, "abort message"))
			continue;
		if (copy_from_user(msg, (void __user *)start[i], 2047))
			break;
		msg[2047] = 0;
		/* skip the size/magic header: print the printable runs */
		for (j = 0; j < 2047; j = k + 1) {
			for (k = j; k < 2047 && msg[k] >= 0x20 && msg[k] < 0x7f; k++)
				;
			if (k - j >= 8) {
				msg[k] = 0;
				pr_info("abort %d %s: %s\n", task_pid_nr(current),
					current->comm, msg + j);
			}
		}
		break;
	}
	kfree(msg);
}

static void spike_signal_probe(void *data, int sig, struct siginfo *info,
			       struct task_struct *task, int group, int result)
{
	struct callback_head *cb;

	if (sig != SIGABRT || !task->mm || (task->flags & PF_KTHREAD))
		return;
	cb = kmalloc(sizeof(*cb), GFP_ATOMIC);
	if (!cb)
		return;
	init_task_work(cb, spike_abort_fn);
	if (task_work_add(task, cb, true))
		kfree(cb);
}

static int spike_reboot_notify(struct notifier_block *nb, unsigned long code,
			       void *cmd)
{
	if (redirect_reboot && (code != SYS_RESTART || !cmd ||
				strcmp(cmd, "recovery"))) {
		char why[96];

		snprintf(why, sizeof(why), "reboot code %lu cmd \"%s\"", code,
			 cmd ? (char *)cmd : "");
		spike_restart_recovery(why);
	}
	if (reboot_panic)
		panic("reboot requested: code %lu, cmd \"%s\"", code,
		      cmd ? (char *)cmd : "");
	return NOTIFY_DONE;
}

static struct notifier_block spike_reboot_nb = {
	.notifier_call = spike_reboot_notify,
	.priority = INT_MAX,
};

static void spike_panic_fn(struct work_struct *work)
{
	panic("panic_after=%u reached", panic_after);
}

static DECLARE_DELAYED_WORK(spike_panic_work, spike_panic_fn);

static void spike_rescue_fn(struct work_struct *work)
{
	redirect_reboot = false;
	reboot_panic = false;
	spike_restart_recovery("rescue_after reached");
}

static DECLARE_DELAYED_WORK(spike_rescue_work, spike_rescue_fn);

static int __init cereus_spike_debug_init(void)
{
	register_reboot_notifier(&spike_reboot_nb);
	if (arm_recovery) {
		spike_set_reboot_mode_recovery();
		spike_write_bcb_recovery();
	}
	if (panic_after)
		schedule_delayed_work(&spike_panic_work, panic_after * HZ);
	if (rescue_after)
		schedule_delayed_work(&spike_rescue_work, rescue_after * HZ);
	if (trace_exec) {
		register_trace_sched_process_exec(spike_exec_probe, NULL);
		register_trace_sched_process_exit(spike_exit_probe, NULL);
		register_trace_signal_generate(spike_signal_probe, NULL);
	}
	if (log_to_expdb) {
		spklog_buf = (void *)__get_free_pages(GFP_KERNEL,
						      get_order(SPKLOG_SIZE));
		if (spklog_buf)
			queue_delayed_work(system_unbound_wq, &spklog_work, 0);
	}
	pr_info("reboot_panic=%d panic_after=%u redirect_reboot=%d rescue_after=%u log_to_expdb=%u trace_exec=%d arm_recovery=%d panic_on_oops=%d\n",
		reboot_panic, panic_after, redirect_reboot, rescue_after,
		log_to_expdb, trace_exec, arm_recovery, panic_on_oops);
	return 0;
}
late_initcall(cereus_spike_debug_init);
