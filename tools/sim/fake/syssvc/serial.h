/* 偽の TOPPERS シリアル。PCにはBluetoothが無いので、キーは1文字も来ないことにする。 */
#pragma once
#include <kernel.h>

typedef struct {
  uint_t reacnt; /* 受信バッファに溜まっている文字数 */
  uint_t wricnt; /* 送信バッファに溜まっている文字数 */
} T_SERIAL_RPOR;

static inline ER serial_ref_por(ID portid, T_SERIAL_RPOR* pk_rpor) {
  (void)portid;
  pk_rpor->reacnt = 0;
  pk_rpor->wricnt = 0;
  return E_OK;
}

static inline ER_UINT serial_rea_dat(ID portid, char* buf, uint_t len) {
  (void)portid;
  (void)buf;
  (void)len;
  return 0;
}
