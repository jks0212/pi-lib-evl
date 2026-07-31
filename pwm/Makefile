CC      := gcc
CFLAGS  := -O2 -Wall -I..

LIB_SRCS := ../pibase.c pwm.c dshot.c esc_protocols.c
LIB_HDRS := ../pibase.h pwm.h dshot.h esc_protocols.h

all: esc_cal motor_test

esc_cal: esc_cal.c $(LIB_SRCS) $(LIB_HDRS)
	$(CC) $(CFLAGS) -o $@ esc_cal.c $(LIB_SRCS)

motor_test: motor_test.c $(LIB_SRCS) $(LIB_HDRS)
	$(CC) $(CFLAGS) -o $@ motor_test.c $(LIB_SRCS)

clean:
	rm -f esc_cal motor_test

.PHONY: all clean
