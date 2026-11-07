// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal debugfs for the XR829 firmware counters (TX/RX A-MPDU statistics,
 * MAC counters) and the firmware A-MPDU length knob.
 */
#include <linux/debugfs.h>
#include <linux/seq_file.h>

#include "xradio.h"
#include "wsm.h"
#include "debugfs.h"
#include "bh.h"

/*
 * The handlers below issue WSM commands: serialise them with mac80211's
 * callbacks and refuse while the bh thread is parked (suspend) or dead.
 */
static int xradio_dbg_wsm_begin(struct xradio_common *hw_priv)
{
	int ret = mutex_lock_interruptible(&hw_priv->conf_mutex);

	if (ret)
		return ret;
	if (hw_priv->bh_error ||
	    atomic_read(&hw_priv->bh_suspend) != XRADIO_BH_RESUMED) {
		mutex_unlock(&hw_priv->conf_mutex);
		return -EBUSY;
	}
	return 0;
}

static void xradio_dbg_wsm_end(struct xradio_common *hw_priv)
{
	mutex_unlock(&hw_priv->conf_mutex);
}

static int xradio_dbg_ampdu_show(struct seq_file *seq, void *v)
{
	struct xradio_common *hw_priv = seq->private;
	struct wsm_ampducounters_table c;
	int ret = xradio_dbg_wsm_begin(hw_priv);

	if (ret)
		return ret;
	ret = wsm_get_ampducounters_table(hw_priv, &c);
	xradio_dbg_wsm_end(hw_priv);
	if (ret)
		return ret;
	seq_printf(seq, "tx_ampdus %u\ntx_mpdus_in_ampdus %u\ntx_octets_l32 %u\ntx_octets_h32 %u\n"
		   "rx_ampdus %u\nrx_mpdus_in_ampdus %u\nrx_octets_l32 %u\nrx_octets_h32 %u\n"
		   "rx_delim_crc_err %u\nimplicit_bar_fail %u\nexplicit_bar_fail %u\n",
		   c.countTxAMPDUs, c.countTxMPDUsInAMPDUs, c.countTxOctetsInAMPDUs_l32,
		   c.countTxOctetsInAMPDUs_h32, c.countRxAMPDUs, c.countRxMPDUsInAMPDUs,
		   c.countRxOctetsInAMPDUs_l32, c.countRxOctetsInAMPDUs_h32,
		   c.countRxDelimeterCRCErrorCount, c.countImplictBARFailures,
		   c.countExplictBARFailures);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(xradio_dbg_ampdu);

static int xradio_dbg_counters_show(struct seq_file *seq, void *v)
{
	struct xradio_common *hw_priv = seq->private;
	struct wsm_counters_table c;
	int ret = xradio_dbg_wsm_begin(hw_priv);

	if (ret)
		return ret;
	ret = wsm_get_counters_table(hw_priv, &c);
	xradio_dbg_wsm_end(hw_priv);
	if (ret)
		return ret;
#define P(n) seq_printf(seq, #n " %u\n", le32_to_cpu(c.count##n))
	P(PlcpErrors); P(FcsErrors); P(TxPackets); P(RxPackets); P(RxPacketErrors);
	P(RtsSuccess); P(RtsFailures); P(RxFramesSuccess); P(TxFramesSuccess);
	P(TxFrameFailures); P(TxFramesRetried); P(TxFramesMultiRetried);
	P(RxFrameDuplicates); P(AckFailures);
#undef P
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(xradio_dbg_counters);

static int xradio_dbg_txstate_show(struct seq_file *seq, void *v)
{
	struct xradio_common *hw_priv = seq->private;
	int i;

	seq_printf(seq, "hw_bufs_used %d tx_lock %d wsm_cmd %d", hw_priv->hw_bufs_used,
		   atomic_read(&hw_priv->tx_lock), !!hw_priv->wsm_cmd.ptr);
	for (i = 0; i < 4; i++) {
		struct xradio_queue *q = &hw_priv->tx_queue[i];

		seq_printf(seq, " q%d[queued %zu pending %zu lock %d over %d]", i, q->num_queued,
			   q->num_pending, q->tx_locked_cnt, q->overfull);
	}
	seq_putc(seq, '\n');
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(xradio_dbg_txstate);

static int xradio_dbg_ba_show(struct seq_file *seq, void *v)
{
	struct xradio_common *hw_priv = seq->private;
	u8 val[4] = { };
	int ret = xradio_dbg_wsm_begin(hw_priv);

	if (ret)
		return ret;
	ret = wsm_read_mib(hw_priv, WSM_MIB_ID_BLOCK_ACK_POLICY, val, 4, 0);
	xradio_dbg_wsm_end(hw_priv);
	if (ret)
		return ret;
	seq_printf(seq, "tx_tid_mask 0x%02x rx_tid_mask 0x%02x (driver ba_tid_mask 0x%02x)\n",
		   val[0], val[2], hw_priv->ba_tid_mask);
	return 0;
}

static int xradio_dbg_ba_open(struct inode *inode, struct file *file)
{
	return single_open(file, xradio_dbg_ba_show, inode->i_private);
}

/* write "<tx mask> <rx mask>" to set the firmware block ack policy */
static ssize_t xradio_dbg_ba_write(struct file *file, const char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	struct xradio_common *hw_priv = ((struct seq_file *)file->private_data)->private;
	char buf[32] = { };
	unsigned int tx, rx;
	int ret;

	if (copy_from_user(buf, ubuf, min(count, sizeof(buf) - 1)))
		return -EFAULT;
	if (sscanf(buf, "%x %x", &tx, &rx) != 2 || tx > 0xff || rx > 0xff)
		return -EINVAL;
	ret = xradio_dbg_wsm_begin(hw_priv);
	if (ret)
		return ret;
	wsm_lock_tx(hw_priv);
	ret = wsm_set_block_ack_policy(hw_priv, tx, rx, 0);
	wsm_unlock_tx(hw_priv);
	xradio_dbg_wsm_end(hw_priv);
	return ret ? ret : count;
}

static const struct file_operations xradio_dbg_ba_fops = {
	.open = xradio_dbg_ba_open,
	.read = seq_read,
	.write = xradio_dbg_ba_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static ssize_t xradio_dbg_ampdu_len_write(struct file *file, const char __user *ubuf,
					  size_t count, loff_t *ppos)
{
	struct xradio_common *hw_priv = file->private_data;
	__le16 val;
	u16 len;
	int ret = kstrtou16_from_user(ubuf, count, 0, &len);

	if (ret)
		return ret;
	val = cpu_to_le16(len);
	ret = xradio_dbg_wsm_begin(hw_priv);
	if (ret)
		return ret;
	ret = wsm_write_mib(hw_priv, WSM_MIB_ID_SET_AMPDU_NUM, &val, sizeof(val), 0);
	xradio_dbg_wsm_end(hw_priv);
	return ret ? ret : count;
}

static const struct file_operations xradio_dbg_ampdu_len_fops = {
	.open = simple_open,
	.write = xradio_dbg_ampdu_len_write,
	.llseek = default_llseek,
};

void xradio_debugfs_init(struct xradio_common *hw_priv)
{
	/* Under the wiphy's directory, so several devices do not collide. */
	struct dentry *d = debugfs_create_dir("xradio",
					      hw_priv->hw->wiphy->debugfsdir);

	hw_priv->debugfs_dir = d;
	debugfs_create_file("ampdu_counters", 0444, d, hw_priv, &xradio_dbg_ampdu_fops);
	debugfs_create_file("counters", 0444, d, hw_priv, &xradio_dbg_counters_fops);
	debugfs_create_file("block_ack", 0644, d, hw_priv, &xradio_dbg_ba_fops);
	debugfs_create_file("txstate", 0444, d, hw_priv, &xradio_dbg_txstate_fops);
	debugfs_create_file("ampdu_len", 0200, d, hw_priv, &xradio_dbg_ampdu_len_fops);
}

void xradio_debugfs_exit(struct xradio_common *hw_priv)
{
	debugfs_remove_recursive(hw_priv->debugfs_dir);
	hw_priv->debugfs_dir = NULL;
}
