/*
 * MIT License
 *
 * Copyright (c) 2025 ksjo
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#ifndef PWM_H
#define PWM_H

#include "pibase.h"

#define CM_PWMCTL   0xA0
#define CM_PWMDIV   0xA4
#define CM_PASSWORD (0x5A << 24)

#define PWM_CTL     0x00
#define PWM_STA     0x04
#define PWM_DMAC    0x08
#define PWM_RNG1    0x10
#define PWM_DAT1    0x14
#define PWM_FIF1    0x18
#define PWM_RNG2    0x20
#define PWM_DAT2    0x24

/* PWM control bits */
#define PWM_ENAB        1
#define PWM_CTL_USEF1   (1 << 5)
#define PWM_DMAC_ENAB   (1u << 31)
#define PWM_DMAC_THRSHLD ((15 << 8) | (15 << 0))

/* =========================================================================
 * PWM DMA Configuration
 * =========================================================================
 * Channel 5 is used for PWM pacing.
 * ========================================================================= */
#define DMA_CHAN        5
#define DMA_PWM_DREQ    5

#define DMA_NO_WIDE_BURSTS  (1u << 26)
#define DMA_WAIT_RESP       (1u << 3)
#define DMA_CB_DEST_INC     (1u << 4)
#define DMA_CB_SRC_INC      (1u << 8)

#define DELAY_TI    (DMA_NO_WIDE_BURSTS | DMA_WAIT_RESP)
#define PWM_TI      ((1u << 6) | ((uint32_t)DMA_PWM_DREQ << 16) | DELAY_TI)

#define MIN_GPIO_NUM    1
/* 파형은 GPSET0/GPCLR0 로만 나간다 — bank0(GPIO 0~31) 밖은 표현할 마스크가
 * 없다. 32 를 허용하면 1u<<32 가 되어 마스크가 0 이 되고 조용히 무출력. */
#define MAX_GPIO_NUM    31
#define MIN_FREQ        1
#define MAX_FREQ        1000000
#define MIN_RANGE       1
#define MAX_RANGE       10000

#define WAVE_NUM    MAX_GPIO_NUM
#define CB_MAX      6000        // max DMA control blocks; enforced in set_frequency()

typedef enum {
    BUF_0,
    BUF_1,
    BUF_2
} BufferIdx;

typedef struct {
    uint32_t gpio;
    int freq;
    int range;
    int period;
    int range_value;
    int period_value;
    int spot_num;
    int *set_spots;
    int *clr_spots;
    bool active;
    bool always_on;
    bool always_off;
    bool need_update;
} Wave;

typedef struct {
    uint32_t gpio;
    uint32_t gpio_reg;
    int spot;
} WaveformEvent;

/* init_pilib(PIBASE_INIT_DMABUF) 이후 호출한다 — DMA 파형 버퍼가 필요해
 * DMABUF 없이 초기화되면 실패한다. */
int  init_pwm_module(void);

/* millis 는 DMA 채널을 리셋한 *뒤* 대기하는 시간이다 — 이 구간에는 파형이
 * 이미 멈춰 있어 핀이 얼어붙은 레벨 그대로 유지된다. HIGH 에서 얼면 그만큼
 * 넓은 펄스로 보이므로, 안전하게 끄려면 호출 전에 스스로 all-low 파형을
 * 흘려 핀을 내려둔 뒤 millis=0 으로 부르는 편이 낫다
 * (esc_proto_deinit 이 그렇게 한다). */
void exit_pwm_module(int millis);

int set_pwm_gpio(int gpio);

/* 캐리어 주파수(Hz). 1,000,000 의 약수여야 한다. */
int set_pwm_frequency(int gpio, int frequency);

/* 듀티 분모. 분자는 set_pwm_value() 가 정한다. */
int set_pwm_range(int gpio, int range);

/* 0 ≤ value ≤ range */
int set_pwm_value(int gpio, int value);

/* 대기 중인 변경을 모아 DMA 파형을 빌드하고 시작한다. */
int apply_pwm(void);

#endif /* PWM_H */
