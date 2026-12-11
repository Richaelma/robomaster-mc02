/**
 * @file j4310_bench_profile.h
 * @brief 仅供离线回归或交叉编译的合成参数与协议向量。
 * @details
 * 本文件不是本车标定；不得把这里的ID、量程、PID、方向或零位复制到config/用于实车。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#pragma once
// Synthetic identities for the independent, receive-only cross-build.
#define MC02_J4310_BENCH_MASTER_ID 0x6a1u
#define MC02_J4310_BENCH_NODE_ID 9u
