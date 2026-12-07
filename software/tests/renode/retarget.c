/* Minimal-Retarget fuer die Host-Tests unter Renode (STM32F103): printf -> USART1. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#define USART1_SR  (*(volatile uint32_t *)0x40013800u)
#define USART1_DR  (*(volatile uint32_t *)0x40013804u)
#define USART1_CR1 (*(volatile uint32_t *)0x4001380Cu)
void SystemInit(void) { USART1_CR1 = (1u << 13) | (1u << 3); }
int _write(int fd, const char *p, int n) { (void)fd; for (int i = 0; i < n; i++) USART1_DR = (uint8_t)p[i]; return n; }
void _exit(int code) { printf("\nEXIT %d\n", code); fflush(stdout); for (;;) {} }
void __assert_func(const char *f, int l, const char *fn, const char *e) { printf("\nASSERT FAIL %s:%d %s: %s\n", f, l, fn, e); _exit(99); }
