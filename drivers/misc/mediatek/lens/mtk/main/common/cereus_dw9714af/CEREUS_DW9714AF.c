// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2015 MediaTek Inc.
 * Copyright (C) 2019 XiaoMi, Inc.
 *
 * DW9714 voice coil motor of the Redmi 6 (cereus) OFILM main camera module.
 *
 * Based on the Xiaomi 4.9 driver CEREUS_DW9714AF_OFILM. The camera HAL looks
 * the lens up by the generic name "DW9714AF", so this file provides the
 * DW9714AF_* entry points of the main lens list and is built instead of
 * common/dw9714af/DW9714AF.c when CONFIG_MTK_LENS_CEREUS_DW9714AF is set.
 *
 * Differences from the generic MTK DW9714AF driver:
 *  - the module is put in advanced mode before the first move, but its SAC
 *    timing (0x06/0x07/0x08 = 0x84/0x01/0x55) only after the lens has been
 *    moved once;
 *  - the current position is read back as one 2-byte read from 0x03;
 *  - on release the lens is not jumped to 0 and powered down: it is lowered
 *    to at most MAX_NOISE_POSITION, switched to mode 0x83 and parked in
 *    MAX_SMOOTH_NOISE_STEP steps, to avoid the click of a hard landing;
 *  - the I2C address is set before every transfer, because AF_PowerDown()
 *    on MT6765 points the shared client at other actuators' addresses.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/uaccess.h>

#include "lens_info.h"

#define AF_DRVNAME "CEREUS_DW9714AF"
#define AF_I2C_SLAVE_ADDR 0x18

#define LOG_INF(format, args...) \
	pr_debug(AF_DRVNAME " [%s] " format, __func__, ##args)
#define LOG_ERR(format, args...) \
	pr_err_ratelimited(AF_DRVNAME " [%s] " format, __func__, ##args)

/* Highest position the lens may be dropped from without a click */
#define MAX_NOISE_POSITION 250
#define MAX_SMOOTH_NOISE_STEP 50
#define SMOOTH_STEP_DELAY_MS 13

enum af_init_state {
	AF_INIT_NONE,
	AF_INIT_ADVANCED,	/* advanced mode, lens not moved yet */
	AF_INIT_DONE,		/* SAC timing applied */
};

struct af_init_cmd {
	u8 cmd[2];
	unsigned int delay_ms;
};

static const struct af_init_cmd af_advanced_mode[] = {
	{ { 0xed, 0xab }, 0 },	/* enter advanced mode */
	{ { 0x02, 0x01 }, 0 },	/* power down */
	{ { 0x02, 0x00 }, 1 },	/* power up */
};

static const struct af_init_cmd af_sac_timing[] = {
	{ { 0x06, 0x84 }, 0 },
	{ { 0x07, 0x01 }, 0 },
	{ { 0x08, 0x55 }, 0 },	/* OFILM module; the SUNNY one used 0x42 */
};

static struct i2c_client *g_pstAF_I2Cclient;
static int *g_pAF_Opened;
static spinlock_t *g_pAF_SpinLock;

static unsigned long g_u4AF_INF;
static unsigned long g_u4AF_MACRO = 1023;
static unsigned long g_u4TargetPosition;
static unsigned long g_u4CurrPosition;
static enum af_init_state g_AF_InitState = AF_INIT_NONE;

static void af_set_addr(void)
{
	g_pstAF_I2Cclient->addr = AF_I2C_SLAVE_ADDR >> 1;
}

static int s4AF_ReadReg(unsigned short *a_pu2Result)
{
	u8 addr = 0x03;
	u8 buf[2];
	int ret;

	af_set_addr();
	ret = i2c_master_send(g_pstAF_I2Cclient, &addr, 1);
	if (ret < 0) {
		LOG_ERR("I2C address write failed: %d\n", ret);
		return -1;
	}

	ret = i2c_master_recv(g_pstAF_I2Cclient, buf, 2);
	if (ret < 0) {
		LOG_ERR("I2C read failed: %d\n", ret);
		return -1;
	}

	*a_pu2Result = (buf[0] << 8) | buf[1];

	return 0;
}

static int s4AF_WriteReg(u16 a_u2Data)
{
	u8 cmd[3] = { 0x03, a_u2Data >> 8, a_u2Data & 0xff };
	int ret;

	af_set_addr();
	ret = i2c_master_send(g_pstAF_I2Cclient, cmd, sizeof(cmd));
	if (ret < 0) {
		LOG_ERR("I2C write of position %u failed: %d\n", a_u2Data, ret);
		return -1;
	}

	return 0;
}

static int af_send_cmds(const struct af_init_cmd *cmds, size_t n)
{
	size_t i;
	int ret;

	af_set_addr();
	for (i = 0; i < n; i++) {
		ret = i2c_master_send(g_pstAF_I2Cclient, cmds[i].cmd, 2);
		LOG_INF("0x%02x <- 0x%02x: %d\n", cmds[i].cmd[0], cmds[i].cmd[1],
			ret);
		if (ret < 0) {
			LOG_ERR("I2C write of 0x%02x failed: %d\n",
				cmds[i].cmd[0], ret);
			return ret;
		}
		if (cmds[i].delay_ms)
			msleep(cmds[i].delay_ms);
	}

	return 0;
}

static void af_set_init_state(enum af_init_state state)
{
	spin_lock(g_pAF_SpinLock);
	g_AF_InitState = state;
	spin_unlock(g_pAF_SpinLock);
}

static inline int getAFInfo(__user struct stAF_MotorInfo *pstMotorInfo)
{
	struct stAF_MotorInfo stMotorInfo;

	memset(&stMotorInfo, 0, sizeof(stMotorInfo));
	stMotorInfo.u4MacroPosition = g_u4AF_MACRO;
	stMotorInfo.u4InfPosition = g_u4AF_INF;
	stMotorInfo.u4CurrentPosition = g_u4CurrPosition;
	stMotorInfo.bIsSupportSR = 1;
	stMotorInfo.bIsMotorMoving = 1;
	stMotorInfo.bIsMotorOpen = *g_pAF_Opened >= 1;

	if (copy_to_user(pstMotorInfo, &stMotorInfo,
			 sizeof(struct stAF_MotorInfo)))
		LOG_INF("copy to user failed when getting motor information\n");

	return 0;
}

static inline int moveAF(unsigned long a_u4Position)
{
	int ret = 0;

	if (a_u4Position > g_u4AF_MACRO || a_u4Position < g_u4AF_INF) {
		LOG_INF("out of range\n");
		return -EINVAL;
	}

	if (*g_pAF_Opened == 1) {
		unsigned short InitPos;

		/*
		 * Like the 4.9 driver, go on even if the module does not
		 * answer: the HAL keeps the motor open either way.
		 */
		if (g_AF_InitState == AF_INIT_NONE &&
		    af_send_cmds(af_advanced_mode,
				 ARRAY_SIZE(af_advanced_mode)) == 0)
			af_set_init_state(AF_INIT_ADVANCED);

		if (s4AF_ReadReg(&InitPos) == 0) {
			LOG_INF("Init Pos %6d\n", InitPos);
			spin_lock(g_pAF_SpinLock);
			g_u4CurrPosition = InitPos;
			spin_unlock(g_pAF_SpinLock);
		} else {
			spin_lock(g_pAF_SpinLock);
			g_u4CurrPosition = 0;
			spin_unlock(g_pAF_SpinLock);
		}

		spin_lock(g_pAF_SpinLock);
		*g_pAF_Opened = 2;
		spin_unlock(g_pAF_SpinLock);
	}

	if (g_u4CurrPosition == a_u4Position)
		return 0;

	spin_lock(g_pAF_SpinLock);
	g_u4TargetPosition = a_u4Position;
	spin_unlock(g_pAF_SpinLock);

	if (s4AF_WriteReg((unsigned short)g_u4TargetPosition) == 0) {
		spin_lock(g_pAF_SpinLock);
		g_u4CurrPosition = g_u4TargetPosition;
		spin_unlock(g_pAF_SpinLock);
	} else {
		LOG_INF("set I2C failed when moving the motor\n");
		ret = -1;
	}

	if (g_AF_InitState == AF_INIT_ADVANCED &&
	    af_send_cmds(af_sac_timing, ARRAY_SIZE(af_sac_timing)) == 0)
		af_set_init_state(AF_INIT_DONE);

	return ret;
}

static inline int setAFInf(unsigned long a_u4Position)
{
	spin_lock(g_pAF_SpinLock);
	g_u4AF_INF = a_u4Position;
	spin_unlock(g_pAF_SpinLock);
	return 0;
}

static inline int setAFMacro(unsigned long a_u4Position)
{
	spin_lock(g_pAF_SpinLock);
	g_u4AF_MACRO = a_u4Position;
	spin_unlock(g_pAF_SpinLock);
	return 0;
}

long DW9714AF_Ioctl(struct file *a_pstFile, unsigned int a_u4Command,
		    unsigned long a_u4Param)
{
	long i4RetValue = 0;

	switch (a_u4Command) {
	case AFIOC_G_MOTORINFO:
		i4RetValue =
			getAFInfo((__user struct stAF_MotorInfo *)(a_u4Param));
		break;

	case AFIOC_T_MOVETO:
		i4RetValue = moveAF(a_u4Param);
		break;

	case AFIOC_T_SETINFPOS:
		i4RetValue = setAFInf(a_u4Param);
		break;

	case AFIOC_T_SETMACROPOS:
		i4RetValue = setAFMacro(a_u4Param);
		break;

	default:
		LOG_INF("No CMD\n");
		i4RetValue = -EPERM;
		break;
	}

	return i4RetValue;
}

static void af_park_smoothly(unsigned long position)
{
	int pos = position;
	u8 mode[2] = { 0x06, 0x83 };
	int ret;

	if (pos > MAX_NOISE_POSITION) {
		pos = MAX_NOISE_POSITION;
		s4AF_WriteReg(pos);
	}

	af_set_addr();
	ret = i2c_master_send(g_pstAF_I2Cclient, mode, sizeof(mode));
	if (ret < 0)
		LOG_ERR("I2C write of 0x06 failed: %d\n", ret);

	while (pos > 0) {
		pos -= MAX_SMOOTH_NOISE_STEP;
		if (pos < MAX_SMOOTH_NOISE_STEP)
			pos = 0;
		LOG_INF("move to %d\n", pos);
		s4AF_WriteReg(pos);
		msleep(SMOOTH_STEP_DELAY_MS);
	}
}

int DW9714AF_Release(struct inode *a_pstInode, struct file *a_pstFile)
{
	LOG_INF("Start\n");

	if (*g_pAF_Opened == 2) {
		af_park_smoothly(g_u4CurrPosition);
		spin_lock(g_pAF_SpinLock);
		g_u4CurrPosition = 0;
		spin_unlock(g_pAF_SpinLock);
	}

	/*
	 * main_lens.c switches the AF supply off after this, so the module
	 * comes back in its reset state and needs the full init again. The
	 * 4.9 driver only reset its state after the SAC timing had been
	 * written, and skipped the advanced mode command after a session
	 * whose only move was to the current position.
	 */
	af_set_init_state(AF_INIT_NONE);

	if (*g_pAF_Opened) {
		LOG_INF("Free\n");
		spin_lock(g_pAF_SpinLock);
		*g_pAF_Opened = 0;
		spin_unlock(g_pAF_SpinLock);
	}

	LOG_INF("End\n");

	return 0;
}

int DW9714AF_SetI2Cclient(struct i2c_client *pstAF_I2Cclient,
			  spinlock_t *pAF_SpinLock, int *pAF_Opened)
{
	g_pstAF_I2Cclient = pstAF_I2Cclient;
	g_pAF_SpinLock = pAF_SpinLock;
	g_pAF_Opened = pAF_Opened;

	/* the HAL takes the lens only for a return value above 0 */
	return 1;
}

int DW9714AF_GetFileName(unsigned char *pFileName)
{
	/*
	 * SUPPORT_GETTING_LENS_FOLDER_NAME is only set for MT6779. Report the
	 * generic folder name if it ever is, as the HAL knows this lens by it.
	 */
#if SUPPORT_GETTING_LENS_FOLDER_NAME
	strscpy(pFileName, "dw9714af", AF_MOTOR_NAME);
#else
	pFileName[0] = '\0';
#endif
	return 1;
}
