/*
 * MIT License
 *
 * Copyright (c) 2026 ksjo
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

/*
 * motor_test.c — Interactive Motor Output Test (Analog + DShot)
 *
 * Drives per-motor signals via esc_protocols.h, covering both backends:
 *   - Analog (pwm):  Standard PWM 50/100/200/400 Hz, OneShot125/42.
 *     Values are pulse widths in microseconds.
 *   - Digital (dshot):  DShot150 (검증·권장), DShot300 (⚠실험 전용 — 간헐 지터,
 *     정밀제어 부적합. 근거는 dshot.h 참조). Values are raw DShot throttle
 *     (0=stop, 1-47=특수커맨드, 48-2047=throttle). Pins must be bank0 GPIO 1-27.
 *
 * Useful for verifying ESC response and confirming throttle ranges after
 * calibration, for either backend through one unified interface.
 *
 * Build  : make motor_test
 * Run    : sudo ./motor_test
 *
 * Commands at the prompt:
 *   <gpio> <value>  — set the motor on GPIO <gpio> to <value>
 *   all <value>     — set all motors to <value>
 *   arm             — re-arm at idle (analog: min pulse / digital: MOTOR_STOP)
 *   state           — hardware/register diagnostic dump (digital only)
 *   q               — stop all motors and exit
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "pibase.h"
#include "esc_protocols.h"

static void flush_line(void)
{
    int c;
    while ((c = getchar()) != '\n' && c != EOF)
        ;
}

/* =========================================================================
 * Motor State
 * ========================================================================= */
static int          s_gpios[MAX_MOTORS];
static int          s_motor_count;
static EscProtoCtx *s_esc;

/* DShot 은 0(MOTOR_STOP)이 throttle 범위(min_us..max_us) 밖의 별도 유효값
 * — esc_proto_set()/set_all() 과 동일한 예외 규칙(esc_protocols.h 참조). */
static int value_ok(int val)
{
    if (esc_proto_is_digital(s_esc) && val == 0) return 1;
    return val >= esc_proto_min_us(s_esc) && val <= esc_proto_max_us(s_esc);
}

static void print_status(void)
{
    int digital = esc_proto_is_digital(s_esc);
    printf("  Current: ");
    for (int i = 0; i < s_motor_count; i++)
        printf("GPIO%-2d=%4d%s%s",
               s_gpios[i], esc_proto_current_us(s_esc, i),
               digital ? "" : "us",
               i < s_motor_count - 1 ? "  " : "\n");
}

/* =========================================================================
 * Main
 * ========================================================================= */
int main(void)
{
    printf("============================================================\n");
    printf("  Motor Output Test  (Analog PWM/OneShot + DShot150/300)\n");
    printf("============================================================\n\n");

    /* --- Signal type selection (menu built from esc_protocols' own table,
     * so newly added protocols show up automatically) --- */
    printf("Signal type:\n");
    for (int i = 0; i < ESC_PROTO_COUNT; i++)
        printf("  %d. %s\n", i + 1, esc_proto_name((EscProto)i));
    printf("\nEnter choice [1-%d]: ", ESC_PROTO_COUNT);
    fflush(stdout);

    int choice = 0;
    if (scanf("%d", &choice) != 1 || choice < 1 || choice > ESC_PROTO_COUNT) {
        fprintf(stderr, "Invalid choice.\n");
        return 1;
    }
    EscProto proto = (EscProto)(choice - 1);

    /* --- GPIO pin input --- */
    printf("\nNumber of motors [1-%d]: ", MAX_MOTORS);
    fflush(stdout);
    if (scanf("%d", &s_motor_count) != 1 ||
        s_motor_count < 1 || s_motor_count > MAX_MOTORS) {
        fprintf(stderr, "Invalid motor count.\n");
        return 1;
    }

    printf("Enter GPIO pin(s), space-separated (1-31; DShot: bank0 1-27 only): ");
    fflush(stdout);
    for (int i = 0; i < s_motor_count; i++) {
        if (scanf("%d", &s_gpios[i]) != 1 || s_gpios[i] < 1 || s_gpios[i] > 31) {
            fprintf(stderr, "\nInvalid GPIO number. Must be 1-31.\n");
            return 1;
        }
    }
    flush_line();  /* consume trailing newline before fgets loop */

    /* --- Init hardware --- */
    if (init_pilib() < 0) {
        fprintf(stderr, "init_pilib failed\n");
        return 1;
    }
    s_esc = esc_proto_init(proto, s_gpios, s_motor_count);
    if (!s_esc) {
        fprintf(stderr, "esc_proto_init failed\n");
        exit_pilib();
        return 1;
    }
    int digital = esc_proto_is_digital(s_esc);

    /* --- Summary --- */
    printf("\n------------------------------------------------------------\n");
    printf("  Signal : %s\n", esc_proto_name(proto));
    printf("  GPIO(s): ");
    for (int i = 0; i < s_motor_count; i++)
        printf("%d%s", s_gpios[i], i < s_motor_count - 1 ? ", " : "\n");
    if (digital)
        printf("  Bounds : %d (min throttle)  —  %d (max throttle)\n",
               esc_proto_min_us(s_esc), esc_proto_max_us(s_esc));
    else
        printf("  Bounds : %d us (min)  —  %d us (max)\n",
               esc_proto_min_us(s_esc), esc_proto_max_us(s_esc));
    printf("------------------------------------------------------------\n");
    printf("  Commands:\n");
    printf("    <gpio> <value>  — set motor on GPIO to value\n");
    printf("    all <value>     — set all motors to value\n");
    printf("    arm             — re-arm at idle\n");
    printf("    state           — register dump (digital only)\n");
    printf("    q               — stop all and quit\n");
    if (digital)
        printf("  ⚠ DShot: 값 1-47 은 throttle 이 아니라 특수커맨드 영역입니다.\n"
               "  ⚠ 프로펠러 제거 상태에서만 테스트하세요.\n");
    printf("------------------------------------------------------------\n\n");

    /* --- Interactive control loop --- */
    char line[64];

    while (1) {
        print_status();
        printf("> ");
        fflush(stdout);

        if (!fgets(line, sizeof(line), stdin))
            break;

        /* strip trailing newline */
        line[strcspn(line, "\n")] = '\0';

        /* quit */
        if (strcmp(line, "q") == 0 || strcmp(line, "Q") == 0)
            break;

        /* re-arm at idle */
        if (strcmp(line, "arm") == 0) {
            if (esc_proto_arm(s_esc) < 0)
                printf("  [!] arm failed\n");
            else
                printf("  armed (idle)\n");
            continue;
        }

        /* register dump */
        if (strcmp(line, "state") == 0) {
            esc_proto_dump(s_esc);
            continue;
        }

        /* "all <value>" */
        int val;
        if (sscanf(line, "all %d", &val) == 1) {
            if (!value_ok(val)) {
                printf("  [!] Out of range: %d-%d%s\n",
                       esc_proto_min_us(s_esc), esc_proto_max_us(s_esc),
                       digital ? " (0=stop 은 예외)" : "");
                continue;
            }
            if (esc_proto_set_all(s_esc, val) < 0 || esc_proto_apply(s_esc) < 0) {
                printf("  [!] set/apply failed\n");
                continue;
            }
            printf("  all -> %d\n", val);
            continue;
        }

        /* "<gpio> <value>" */
        int gpio;
        if (sscanf(line, "%d %d", &gpio, &val) == 2) {
            int registered = 0;
            for (int i = 0; i < s_motor_count; i++)
                if (s_gpios[i] == gpio) { registered = 1; break; }
            if (!registered) {
                printf("  [!] GPIO %d not registered.\n", gpio);
                continue;
            }
            if (!value_ok(val)) {
                printf("  [!] Out of range: %d-%d%s\n",
                       esc_proto_min_us(s_esc), esc_proto_max_us(s_esc),
                       digital ? " (0=stop 은 예외)" : "");
                continue;
            }
            if (esc_proto_set(s_esc, gpio, val) < 0 || esc_proto_apply(s_esc) < 0) {
                printf("  [!] set/apply failed\n");
                continue;
            }
            printf("  GPIO %d -> %d\n", gpio, val);
            continue;
        }

        if (line[0] != '\0')
            printf("  [?] Usage: <gpio> <value>  |  all <value>  |  arm  |  state  |  q\n");
    }

    /* --- Shutdown --- */
    printf("\nStopping all motors...\n");
    esc_proto_deinit(s_esc);
    exit_pilib();

    printf("Done.\n");
    return 0;
}
