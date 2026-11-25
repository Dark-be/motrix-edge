# Confidential Information of Motphys. Not for disclosure or distribution without Motphys's prior
# written consent.
#
# This software contains code, techniques and know-how which is confidential and proprietary to
# Motphys.
#
# Product and Trade Secret source code contains trade secrets of Motphys.
#
# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
#
# This software belongs to the Intellectual Property of Motphys. Use of this software is subject to
# the terms and conditions in the license file accompanying. You may not use this software except
# in compliance with the license file.

"""采样时间元数据：Unix 整数纳秒，随数据传递至采集器。"""

KEY_TIMESTAMP_NS = "timestamp_ns"  # sensor frame 的主流（彩色）Unix 时间
# sensor frame 以 SDK 流名索引（color/depth）；recorder event 以契约话题名索引。
KEY_TIMESTAMPS_NS = "timestamps_ns"
KEY_TIMESTAMP_METADATA = "timestamp_metadata"  # 与 timestamps_ns 使用相同层级的键

# Live recorder queueing is bounded to seconds. One day leaves ample operational tolerance while
# rejecting seconds-as-nanoseconds and device-relative clocks before they distort episode time.
MAX_TIMESTAMP_SKEW_NS = 24 * 60 * 60 * 1_000_000_000
