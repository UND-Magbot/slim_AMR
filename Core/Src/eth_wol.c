/* eth_wol.c - STM 보드 랜 포트로 로봇 PC 를 켠다 (Wake-on-LAN, 2026-12-04)
 *
 * 왜: 릴레이가 없어 STM 이 PC 전원을 직접 켜지 못한다. 12/04 사용자가 윈도우 노트북에서
 *     매직 패킷으로 로봇 PC(MSI Cubi, RTL8125 x2)가 켜지는 것을 확인했다. 그래서 전원
 *     버튼(PA15)을 누르면 STM 이 같은 패킷을 보낸다. PC 랜 포트는 라이다에 쓰이므로
 *     PC 포트 - 허브 - (라이다, STM 보드) 로 묶어야 패킷이 닿는다.
 *
 * - RMII, LQFP100 표준 핀 (모두 AF11):
 *     REF_CLK PA1, MDIO PA2, CRS_DV PA7, MDC PC1, RXD0 PC4, RXD1 PC5,
 *     TX_EN PB11, TXD0 PB12, TXD1 PB13
 *   (예전에 CAN2 를 PB12/PB13 에 시험했을 때 안 됐던 것도 이 핀들이 랜 칩에 물려 있어서로 보인다.)
 * - 랜 칩(PHY) 모델은 모른다. MDIO 주소 0~31 을 읽어 처음 응답하는 것을 쓴다. 속도 · 이중은
 *   표준 레지스터(4 ANAR, 5 ANLPAR)로 맞춘다 — 칩 종류와 상관없다.
 * - 받기는 하지 않는다(수신 버퍼를 주지 않음). 보내기만.
 * - 패킷: 목적지 FF:FF:FF:FF:FF:FF, 이더타입 0x0842, 내용 FF x6 + 대상 MAC x16.
 *   대상은 PC 랜 포트 두 개 모두 (eno1 ..8B, enp2s0 ..8C) — 허브를 어느 쪽에 달아도 된다.
 * - D-캐시를 쓰지 않는 구성이라 디스크립터 · 버퍼 캐시 정리는 필요 없다. .bss 는 RAM_D1(AXI)
 *   이라 ETH DMA 가 읽을 수 있다(DTCM 이면 안 됨).
 *
 * Console:  m      랜 칩 · 링크 상태
 *           m w    매직 패킷 지금 보내기                                         */
#include "eth_wol.h"
#include "main.h"

#include <stdio.h>
#include <string.h>

static ETH_HandleTypeDef  s_heth;
static ETH_DMADescTypeDef s_rxDesc[ETH_RX_DESC_CNT] __attribute__((aligned(32)));
static ETH_DMADescTypeDef s_txDesc[ETH_TX_DESC_CNT] __attribute__((aligned(32)));
static uint8_t            s_frame[128] __attribute__((aligned(32)));
static uint8_t            s_mac[6] = { 0x02U, 0x55U, 0x4EU, 0x44U, 0x41U, 0x4DU };  /* 로컬 관리 주소 */

/* 로봇 PC 랜 포트 (12/04 확인) */
static const uint8_t s_pcMac[2][6] =
{
  { 0xFCU, 0x9DU, 0x05U, 0x1FU, 0x8AU, 0x8BU },   /* eno1   */
  { 0xFCU, 0x9DU, 0x05U, 0x1FU, 0x8AU, 0x8CU },   /* enp2s0 */
};

static uint8_t  s_ready   = 0U;     /* HAL_ETH_Init ok */
static uint8_t  s_started = 0U;     /* HAL_ETH_Start done */
static int32_t  s_phy     = -1;     /* MDIO address */
static uint32_t s_phyId   = 0U;
static uint32_t s_sent    = 0U;

void HAL_ETH_MspInit(ETH_HandleTypeDef *heth)
{
  GPIO_InitTypeDef g = {0};
  (void)heth;

  __HAL_RCC_ETH1MAC_CLK_ENABLE();
  __HAL_RCC_ETH1TX_CLK_ENABLE();
  __HAL_RCC_ETH1RX_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  g.Mode      = GPIO_MODE_AF_PP;
  g.Pull      = GPIO_NOPULL;
  g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  g.Alternate = GPIO_AF11_ETH;
  g.Pin = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_7;
  HAL_GPIO_Init(GPIOA, &g);
  g.Pin = GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5;
  HAL_GPIO_Init(GPIOC, &g);
  g.Pin = GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13;
  HAL_GPIO_Init(GPIOB, &g);
}

static uint32_t Phy_Read(uint32_t reg)
{
  uint32_t v = 0xFFFFU;
  if ((s_phy < 0) || (HAL_ETH_ReadPHYRegister(&s_heth, (uint32_t)s_phy, reg, &v) != HAL_OK))
  {
    return 0xFFFFU;
  }
  return v & 0xFFFFU;
}

static void Phy_Probe(void)
{
  s_phy = -1;
  for (uint32_t a = 0U; a < 32U; ++a)
  {
    uint32_t id1 = 0xFFFFU, id2 = 0xFFFFU;
    if ((HAL_ETH_ReadPHYRegister(&s_heth, a, 2U, &id1) == HAL_OK)
        && (HAL_ETH_ReadPHYRegister(&s_heth, a, 3U, &id2) == HAL_OK)
        && ((id1 & 0xFFFFU) != 0xFFFFU) && ((id1 & 0xFFFFU) != 0U))
    {
      s_phy   = (int32_t)a;
      s_phyId = ((id1 & 0xFFFFU) << 16) | (id2 & 0xFFFFU);
      return;
    }
  }
}

/* 1 = link up. Sets the MAC speed / duplex from the negotiated result. */
static uint8_t Phy_LinkSetMac(uint8_t print)
{
  uint32_t bsr = Phy_Read(1U);
  bsr = Phy_Read(1U);                  /* link bit latches low: read twice */
  if ((bsr == 0xFFFFU) || !(bsr & 0x0004U))
  {
    if (print)
    {
      printf("[ETH] link down (PHY addr %ld, BSR %04lX)\r\n", (long)s_phy, (unsigned long)bsr);
    }
    return 0U;
  }
  uint32_t common = Phy_Read(4U) & Phy_Read(5U);
  uint32_t speed  = ETH_SPEED_10M, duplex = ETH_HALFDUPLEX_MODE;
  if (common & 0x0100U)      { speed = ETH_SPEED_100M; duplex = ETH_FULLDUPLEX_MODE; }
  else if (common & 0x0080U) { speed = ETH_SPEED_100M; duplex = ETH_HALFDUPLEX_MODE; }
  else if (common & 0x0040U) { speed = ETH_SPEED_10M;  duplex = ETH_FULLDUPLEX_MODE; }

  ETH_MACConfigTypeDef mc;
  if (HAL_ETH_GetMACConfig(&s_heth, &mc) == HAL_OK)
  {
    mc.Speed      = speed;
    mc.DuplexMode = duplex;
    (void)HAL_ETH_SetMACConfig(&s_heth, &mc);
  }
  if (print)
  {
    printf("[ETH] link up %s %s\r\n", (speed == ETH_SPEED_100M) ? "100M" : "10M",
           (duplex == ETH_FULLDUPLEX_MODE) ? "full" : "half");
  }
  return 1U;
}

void EthWol_Init(void)
{
  s_heth.Instance            = ETH;
  s_heth.Init.MACAddr        = s_mac;
  s_heth.Init.MediaInterface = HAL_ETH_RMII_MODE;
  s_heth.Init.TxDesc         = s_txDesc;
  s_heth.Init.RxDesc         = s_rxDesc;
  s_heth.Init.RxBuffLen      = 1536U;
  memset(s_txDesc, 0, sizeof(s_txDesc));
  memset(s_rxDesc, 0, sizeof(s_rxDesc));

  if (HAL_ETH_Init(&s_heth) != HAL_OK)
  {
    /* 대개 랜 칩의 50MHz REF_CLK 가 없을 때(칩 없음 / 전원 없음) 소프트 리셋이 안 끝난다. */
    printf("[ETH] init failed (err 0x%08lX) - no PHY clock? WoL off\r\n",
           (unsigned long)s_heth.ErrorCode);
    s_ready = 0U;
    return;
  }
  s_ready = 1U;
  Phy_Probe();
  if (s_phy < 0)
  {
    printf("[ETH] no PHY answered on MDIO 0..31 - WoL off\r\n");
    return;
  }
  printf("[ETH] PHY addr %ld id %08lX\r\n", (long)s_phy, (unsigned long)s_phyId);
  (void)Phy_LinkSetMac(1U);
}

static void Frame_Build(const uint8_t *target)
{
  uint8_t *p = s_frame;
  memset(p, 0xFF, 6);                p += 6;        /* broadcast */
  memcpy(p, s_mac, 6);               p += 6;
  *p++ = 0x08U; *p++ = 0x42U;                       /* WoL ethertype */
  memset(p, 0xFF, 6);                p += 6;
  for (uint8_t k = 0U; k < 16U; ++k)
  {
    memcpy(p, target, 6);            p += 6;
  }
}

void EthWol_Send(const char *why)
{
  if (!s_ready || (s_phy < 0))
  {
    printf("[ETH] WoL not sent (%s) - Ethernet not ready\r\n", why ? why : "-");
    return;
  }
  if (!Phy_LinkSetMac(0U))
  {
    printf("[ETH] WoL not sent (%s) - link down (LAN cable / hub?)\r\n", why ? why : "-");
    return;
  }
  if (!s_started)
  {
    if (HAL_ETH_Start(&s_heth) != HAL_OK)
    {
      printf("[ETH] start failed (state %lu)\r\n", (unsigned long)s_heth.gState);
      return;
    }
    s_started = 1U;
  }
  uint8_t ok = 0U;
  for (uint8_t i = 0U; i < 2U; ++i)
  {
    ETH_BufferTypeDef        buf = {0};
    ETH_TxPacketConfigTypeDef tx = {0};
    Frame_Build(s_pcMac[i]);
    buf.buffer     = s_frame;
    buf.len        = 14U + 102U;
    buf.next       = NULL;
    tx.Attributes  = ETH_TX_PACKETS_FEATURES_CRCPAD;
    tx.CRCPadCtrl  = ETH_CRC_PAD_INSERT;
    tx.Length      = buf.len;
    tx.TxBuffer    = &buf;
    if (HAL_ETH_Transmit(&s_heth, &tx, 20U) == HAL_OK)
    {
      ok++;
    }
    (void)HAL_ETH_ReleaseTxPacket(&s_heth);
  }
  s_sent++;
  printf("[ETH] WoL sent %u/2 (%s, #%lu)\r\n", (unsigned)ok, why ? why : "-", (unsigned long)s_sent);
}

void EthWol_ConsoleCmd(char *args)
{
  while (*args == ' ')
  {
    args++;
  }
  if (*args == 'w')
  {
    EthWol_Send("console");
    return;
  }
  if (*args == 's')                   /* m s : raw MDIO scan (diagnosis) */
  {
    printf("[ETH] MDIO scan: ready=%u MACMDIOAR=%08lX HCLK=%lu\r\n", (unsigned)s_ready,
           (unsigned long)ETH->MACMDIOAR, (unsigned long)HAL_RCC_GetHCLKFreq());
    for (uint32_t a = 0U; a < 32U; ++a)
    {
      uint32_t v1 = 0xDEADU, v2 = 0xDEADU;
      HAL_StatusTypeDef r1 = HAL_ETH_ReadPHYRegister(&s_heth, a, 1U, &v1);
      HAL_StatusTypeDef r2 = HAL_ETH_ReadPHYRegister(&s_heth, a, 2U, &v2);
      printf("[ETH] a%02lu r1=%d %04lX r2=%d %04lX\r\n", (unsigned long)a, (int)r1,
             (unsigned long)(v1 & 0xFFFFU), (int)r2, (unsigned long)(v2 & 0xFFFFU));
    }
    return;
  }
  if (!s_ready)
  {
    printf("[ETH] not initialised (init failed at boot)\r\n");
    return;
  }
  if (s_phy < 0)
  {
    Phy_Probe();
  }
  printf("[ETH] PHY addr %ld id %08lX sent %lu\r\n", (long)s_phy, (unsigned long)s_phyId,
         (unsigned long)s_sent);
  (void)Phy_LinkSetMac(1U);
}
