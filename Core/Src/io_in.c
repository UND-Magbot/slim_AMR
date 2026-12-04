/* io_in.c - external inputs (2026-12-04, 1단계: 읽어서 알리기만 한다)
 *
 * 사용자가 12/04 에 알려 준 배선:
 *   PC0, PE1, PB7, PB4   근접센서 4개 (prox1..prox4)
 *   PB3                  ESTOP
 *   PD3                  소리 버튼   (12/04 사용자 정정: 처음엔 PD3 전원 · PA15 소리라고 했음)
 *   PA15                 전원 버튼
 *
 * 레벨 (12/04 사용자가 눌러 보고 확인): ESTOP · 전원 · 소리 버튼은 평소 0, 누르면 1.
 *   ESTOP 은 평소 GND 로 닫혀 있어 선이 끊겨도 1(비상정지)이 된다. 근접센서는 미확인.
 *
 * ESTOP (2단계, 12/04 사용자: "풀었다가 해제되면 다시 움직이는게 나을거같아"):
 *   - 1 이 되는 순간 L2DB_ReleaseAll (바퀴 0, 리프트 정지, 축 해제 — 12/04 사용자 요청). PC 를 거치지 않는다.
 *   - 0 이 되면 L2DB_InitAll 로 축을 다시 잡는다.
 *   - 1 인 동안 바퀴 속도 지령은 모두 0 으로 바꾸고(L2DB_SetSpeed*), 리프트 올림·내림은 거부.
 *   - 0 이 되면 그냥 다시 지령을 받는다(자동 해제). 하던 일을 잇는 것은 PC(api_node) 몫.
 *   - '[ESTOP] on' / '[ESTOP] off' 줄을 낸다. 막힌 지령은 1초에 한 줄만 알린다.
 *
 * - 근접센서 4개는 내부 풀다운, 나머지는 내부 풀업(약 40k) (12/04 시험으로 정함, 아래 참고).
 * - (옛 설명) 입력은 내부 풀업(약 40k)으로 둔다. 접점이 GND 로 닫히는 버튼 · NPN 오픈 컬렉터
 *   센서는 이렇게 해야 떠 있지 않고, 3.3V 로 밀어 주는 출력이면 풀업이 있어도 상관없다.
 * - PB3 / PB4 / PA15 는 리셋 직후 JTAG 핀이다. 우리는 DFU 로만 굽고 SWD(PA13/PA14)도
 *   안 쓰므로 일반 입력으로 바꿔도 된다.
 * - 10ms 마다 읽고 3번(30ms) 연속 같은 값이어야 바뀐 것으로 본다(접점 떨림).
 * - 바뀌면 바로, 그 밖에는 2초마다 한 줄:
 *     [IO] PC0=1 PE1=1 PB7=1 PB4=1 PB3=1 PD3=1 PA15=1 ch=PB3
 *   ch= 는 이번에 바뀐 핀(주기 줄은 ch=-). base_node 가 이 줄을 읽는다.
 *
 * Console: e   지금 값 한 줄                                                    */
#include "io_in.h"
#include "eth_wol.h"
#include "main.h"

#include <stdio.h>
#include <string.h>

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t      pin;
  const char   *name;
} IoInDef_t;

static const IoInDef_t s_in[] =
{
  { GPIOC, GPIO_PIN_0,  "PC0"  },   /* prox1 */
  { GPIOE, GPIO_PIN_1,  "PE1"  },   /* prox2 */
  { GPIOB, GPIO_PIN_7,  "PB7"  },   /* prox3 */
  { GPIOB, GPIO_PIN_4,  "PB4"  },   /* prox4 */
  { GPIOB, GPIO_PIN_3,  "PB3"  },   /* ESTOP */
  { GPIOD, GPIO_PIN_3,  "PD3"  },   /* sound button */
  { GPIOA, GPIO_PIN_15, "PA15" },   /* power button */
};
#define IO_N            ((uint8_t)(sizeof(s_in) / sizeof(s_in[0])))
#define IO_ESTOP        4U          /* index of PB3 in s_in */
#define IO_POWER        6U          /* index of PA15 (power button) in s_in */
#define IO_STABLE_N     3U          /* 3 x 10 ms */
#define IO_REPORT_MS    2000U

static uint32_t s_stable  = 0U;     /* debounced levels */
static uint32_t s_cand    = 0U;     /* last raw sample */
static uint8_t  s_candCnt = 0U;
static uint32_t s_lastMs  = 0U;
static uint8_t  s_ready   = 0U;
static uint32_t s_blockMs = 0U;
static uint32_t s_blockN  = 0U;

#include <stdbool.h>
void L2DB_StopAll(void);
void L2DB_ReleaseAll(void);
bool L2DB_InitAll(void);

uint8_t IoIn_EstopActive(void)
{
  return (uint8_t)((s_stable >> IO_ESTOP) & 1UL);
}

void IoIn_EstopBlocked(void)
{
  s_blockN++;
  if ((HAL_GetTick() - s_blockMs) >= 1000U)
  {
    s_blockMs = HAL_GetTick();
    printf("[ESTOP] motion held at 0 (%lu)\r\n", (unsigned long)s_blockN);
  }
}

static uint32_t IoIn_Raw(void)
{
  uint32_t b = 0U;
  for (uint8_t i = 0U; i < IO_N; ++i)
  {
    if (HAL_GPIO_ReadPin(s_in[i].port, s_in[i].pin) == GPIO_PIN_SET)
    {
      b |= (1UL << i);
    }
  }
  return b;
}

void IoIn_Init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  g.Mode  = GPIO_MODE_INPUT;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  for (uint8_t i = 0U; i < IO_N; ++i)
  {
    /* 2026-12-04 근접센서는 PNP(감지 = HIGH, 평소 출력이 떠 있음) → 풀다운. 풀업이면 늘 1 로 읽혔다.
     * ESTOP · 버튼은 풀업 그대로. */
    g.Pull = (i < 4U) ? GPIO_PULLDOWN : GPIO_PULLUP;
    g.Pin  = s_in[i].pin;
    HAL_GPIO_Init(s_in[i].port, &g);
  }
  HAL_Delay(2);                      /* let the pull-ups settle */
  s_stable  = IoIn_Raw();
  s_cand    = s_stable;
  s_candCnt = 0U;
  s_lastMs  = HAL_GetTick();
  s_ready   = 1U;
  if (IoIn_EstopActive())
  {
    printf("[ESTOP] on (at boot)\r\n");
  }
}

uint32_t IoIn_Bits(void)
{
  return s_stable;
}

static void IoIn_Line(const char *ch)
{
  char buf[96];
  int  n = snprintf(buf, sizeof(buf), "[IO]");
  for (uint8_t i = 0U; (i < IO_N) && (n > 0) && (n < (int)sizeof(buf)); ++i)
  {
    n += snprintf(buf + n, sizeof(buf) - (size_t)n, " %s=%u", s_in[i].name,
                  (unsigned)((s_stable >> i) & 1UL));
  }
  printf("%s ch=%s\r\n", buf, ch);
}

void IoIn_Print(const char *why)
{
  IoIn_Line((why != NULL) ? why : "-");
}

void IoIn_Poll(void)
{
  if (!s_ready)
  {
    return;
  }
  uint32_t raw = IoIn_Raw();
  if (raw != s_cand)
  {
    s_cand    = raw;
    s_candCnt = 1U;
  }
  else if (s_candCnt < IO_STABLE_N)
  {
    s_candCnt++;
  }

  if ((s_candCnt >= IO_STABLE_N) && (s_cand != s_stable))
  {
    uint32_t diff = s_cand ^ s_stable;
    s_stable = s_cand;
    if ((diff >> IO_ESTOP) & 1UL)
    {
      if (IoIn_EstopActive())
      {
        /* 12/04 사용자: "비상정지 누르면 축해제도 같이" — 0 rpm + 리프트 정지 뒤 축 해제(바퀴 풀림) */
        L2DB_ReleaseAll();
        printf("[ESTOP] on - axes released\r\n");
      }
      else
      {
        bool ok = L2DB_InitAll();    /* 풀면 축을 다시 잡는다 (0 rpm, 이득 설정 포함) */
        printf("[ESTOP] off - axes %s\r\n", ok ? "enabled" : "ENABLE FAILED");
      }
    }
    /* 2026-12-04 전원 버튼을 누르면 PC 를 깨우는 매직 패킷 (eth_wol.c). PC 가 켜져 있으면
     * 무시되므로 늘 보낸다. 길게 누르면 PC 쪽(api_node)이 안전 종료한다. */
    if (((diff >> IO_POWER) & 1UL) && ((s_stable >> IO_POWER) & 1UL))
    {
      EthWol_Send("power button");
    }
    for (uint8_t i = 0U; i < IO_N; ++i)
    {
      if ((diff >> i) & 1UL)
      {
        IoIn_Line(s_in[i].name);     /* one line per changed pin */
      }
    }
    s_lastMs = HAL_GetTick();
    return;
  }

  if ((HAL_GetTick() - s_lastMs) >= IO_REPORT_MS)
  {
    s_lastMs = HAL_GetTick();
    IoIn_Line("-");
  }
}

/* 근접센서 4개(PC0 PE1 PB7 PB4)의 입력 방식을 바꿔 본다 (진단, RAM 만 — 리셋하면 풀업).
 * 2026-12-04 리프트를 올리고 내려도 4개가 계속 1 이었다. 센서가 PNP(감지 때 전압을 냄, 평소 출력이
 * 떠 있음)면 풀업에서는 늘 1 로 읽힌다 → 풀다운에서 다시 본다.                         */
#define IO_PROX_N       4U
void IoIn_ConsoleCmd(char *args)
{
  while (*args == ' ')
  {
    args++;
  }
  uint32_t pull = 0xFFU;
  const char *nm = "";
  if (*args == 'u')      { pull = GPIO_PULLUP;   nm = "pull-up"; }
  else if (*args == 'd') { pull = GPIO_PULLDOWN; nm = "pull-down"; }
  else if (*args == 'n') { pull = GPIO_NOPULL;   nm = "no pull"; }
  if (pull != 0xFFU)
  {
    GPIO_InitTypeDef g = {0};
    g.Mode  = GPIO_MODE_INPUT;
    g.Pull  = pull;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    for (uint8_t i = 0U; i < IO_PROX_N; ++i)
    {
      g.Pin = s_in[i].pin;
      HAL_GPIO_Init(s_in[i].port, &g);
    }
    HAL_Delay(5);
    printf("[IO] prox inputs -> %s\r\n", nm);
  }
  /* 떨림 거르기 없이 지금 핀 값 그대로 */
  uint32_t raw = IoIn_Raw();
  printf("[IO] raw prox PC0=%u PE1=%u PB7=%u PB4=%u\r\n",
         (unsigned)(raw & 1UL), (unsigned)((raw >> 1) & 1UL),
         (unsigned)((raw >> 2) & 1UL), (unsigned)((raw >> 3) & 1UL));
  IoIn_Line("-");
}
