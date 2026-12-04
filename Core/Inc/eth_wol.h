/* eth_wol.h - STM 보드 랜 포트로 PC 깨우기(Wake-on-LAN 매직 패킷) (2026-12-04) */
#ifndef ETH_WOL_H
#define ETH_WOL_H

#include <stdint.h>

void EthWol_Init(void);              /* boot: ETH + PHY probe, prints [ETH] lines */
void EthWol_Send(const char *why);   /* magic packets to both PC LAN ports */
void EthWol_ConsoleCmd(char *args);  /* console 'm' */

#endif /* ETH_WOL_H */
