/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef _UFS_H
#define _UFS_H

struct udevice;

/**
 * ufs_probe() - initialize all devices in the UFS uclass
 *
 * Return: 0 if Ok, -ve on error
 */
int ufs_probe(void);

/**
 * ufs_probe_dev() - initialize a particular device in the UFS uclass
 *
 * @index: index in the uclass sequence
 *
 * Return: 0 if successfully probed, -ve on error
 */
int ufs_probe_dev(int index);

/**
 * ufs_get_boot_lun() - read the bBootLunEn attribute of a UFS device
 *
 * @ufs_dev: probed device in the UFS uclass
 * @lun: returns the enabled boot LU (0: none, 1: Boot LU A, 2: Boot LU B)
 *
 * Return: 0 if Ok, -ve on error
 */
int ufs_get_boot_lun(struct udevice *ufs_dev, u32 *lun);

/**
 * ufs_set_boot_lun() - write the bBootLunEn attribute of a UFS device
 *
 * @ufs_dev: probed device in the UFS uclass
 * @lun: boot LU to enable (0: none, 1: Boot LU A, 2: Boot LU B)
 *
 * Return: 0 if Ok, -ve on error
 */
int ufs_set_boot_lun(struct udevice *ufs_dev, u32 lun);

#endif
