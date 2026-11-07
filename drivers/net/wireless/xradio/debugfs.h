/* SPDX-License-Identifier: GPL-2.0 */
#ifndef XRADIO_DEBUGFS_H
#define XRADIO_DEBUGFS_H
struct xradio_common;
void xradio_debugfs_init(struct xradio_common *hw_priv);
void xradio_debugfs_exit(struct xradio_common *hw_priv);
#endif
