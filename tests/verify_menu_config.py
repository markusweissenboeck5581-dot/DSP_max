# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Exercise the flash config loader against a simulated sector and legacy padding."""
from pathlib import Path
import subprocess
import tempfile

source = Path("src/config_store.c").read_text()
program = r"""
#include <assert.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include "config_store.h"
#define FLASH_PAGE_SIZE 256
#define FLASH_SECTOR_SIZE 4096
#define PICO_FLASH_SIZE_BYTES FLASH_SECTOR_SIZE
#define XIP_BASE ((uintptr_t)sector)
#define save_and_disable_interrupts() 0u
#define restore_interrupts(x) ((void)(x))
#define __not_in_flash_func(x) x
#define flash_range_erase(off,n) memset(sector+(off),0xff,n)
#define flash_range_program(off,p,n) memcpy(sector+(off),p,n)
_Alignas(16) static unsigned char sector[FLASH_SECTOR_SIZE];
"""
program += source[source.index("#define CONFIG_STORE_MAGIC"):]
program += r"""
int main(void) {
    dspmax_runtime_config_t cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT, loaded;
    volume_pot_cal_t cal = {100,3900,1.5f}, result;
    assert(!config_store_load(&cfg,&result));
    assert(cfg.clk_source==DSPMAX_CLK_SRC_EXT_MCLK && cfg.dac_profile==DP_PCM1704);
    assert(config_store_save(&cfg,&cal));
    assert(config_store_load(&loaded,&result)==5 && loaded.clk_source==DSPMAX_CLK_SRC_EXT_MCLK);
    cfg.clk_source = DSPMAX_CLK_SRC_BCLK;
    assert(config_store_save(&cfg,&cal));
    assert(config_store_load(&loaded,&result)==5 && loaded.clk_source==DSPMAX_CLK_SRC_BCLK);
    cfg.clk_source = DSPMAX_CLK_SRC_INTERNAL;
    cfg.latency_profile = 3;
    cfg.dac_profile = 5;
    cfg.dac_bck = 2;
    cfg.menu_hold_100ms = 7;
    cfg.oled_dim_timeout_s = 300;
    cfg.dem_mode = DSPMAX_DEM_4X;
    cfg.dem_spread = DSPMAX_DEM_SPREAD_3PCT;
    assert(config_store_save(&cfg,&cal));
    assert(config_store_load(&loaded,&result) == 5 && loaded.latency_profile==3);
    assert(loaded.dac_profile==5 && loaded.dac_bck==2);
    assert(loaded.clk_source==DSPMAX_CLK_SRC_INTERNAL);
    assert(loaded.dem_mode==DSPMAX_DEM_4X && loaded.dem_spread==DSPMAX_DEM_SPREAD_3PCT);
    assert(loaded.menu_hold_100ms == 7);
    config_blob_t blob;
    memcpy(&blob, sector, sizeof(blob));
    blob.version = 4;
    blob.crc32 = calc_crc32(&blob, offsetof(config_blob_t, crc32));
    memcpy(sector,&blob,sizeof(blob));
    assert(config_store_load(&loaded,&result) == 4 && loaded.latency_profile==3);
    assert(loaded.dem_mode==DSPMAX_DEM_OFF && loaded.dem_spread==DSPMAX_DEM_SPREAD_OFF);
    blob.version = 3;
    blob.crc32 = calc_crc32(&blob, offsetof(config_blob_t, crc32));
    memcpy(sector,&blob,sizeof(blob));
    assert(config_store_load(&loaded,&result) == 3 && loaded.latency_profile==3);
    assert(!loaded.dac_profile && !loaded.dac_bck);
    blob.version = 2;
    blob.crc32 = calc_crc32(&blob, offsetof(config_blob_t, crc32));
    memcpy(sector,&blob,sizeof(blob));
    assert(config_store_load(&loaded,&result)==2 && loaded.latency_profile==0 && loaded.menu_hold_100ms==7);
    blob.version = 1; /* A valid-looking hold value in V1 is still padding. */
    blob.crc32 = calc_crc32(&blob, offsetof(config_blob_t, crc32));
    memcpy(sector,&blob,sizeof(blob));
    assert(config_store_load(&loaded,&result) == 1);
    assert(loaded.menu_hold_100ms == 20 && loaded.oled_dim_timeout_s == 300);
    assert(loaded.oled_brightness == cfg.oled_brightness && result.gamma == cal.gamma);
    cfg.menu_hold_100ms = 51;
    assert(config_store_save(&cfg,&cal));
    assert(config_store_load(&loaded,&result) == 5 && loaded.menu_hold_100ms == 20);
    sector[offsetof(config_blob_t, cfg)] ^= 1;
    assert(!config_store_load(&loaded,&result));
}
"""
with tempfile.TemporaryDirectory() as tmp:
    pico = Path(tmp)/"pico"
    pico.mkdir()
    (pico/"types.h").write_text("typedef unsigned uint;\n")
    exe = Path(tmp)/"config"
    subprocess.run(["gcc", "-std=c11", "-O2", "-g", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=undefined", "-fno-sanitize-recover=all", "-I"+tmp,
                    "-Itests/stubs", "-Isrc", "-x", "c", "-", "-o", exe],
                   input=program, text=True, check=True)
    subprocess.run([exe], check=True)
