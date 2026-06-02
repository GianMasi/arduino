#ifndef _COLORED_PRINTF_H
#define _COLORED_PRINTF_H

#include <avr/pgmspace.h>
#include <stdio.h>

// ANSI color sequences direttamente da flash
#define ANSI_COLOR_NOR   "\033[0m"
#define ANSI_COLOR_RED   "\033[1;31m"
#define ANSI_COLOR_GRE   "\033[1;32m"
#define ANSI_COLOR_YEL   "\033[1;33m"
#define ANSI_COLOR_BLU   "\033[1;34m"
#define ANSI_COLOR_PUR   "\033[1;35m"
#define ANSI_COLOR_CYA   "\033[1;36m"

// Print colorati: usa SEMPRE stringhe letterali!
#define PRINT_TO_CONSOLE(fmt, ...)        printf_P(PSTR(fmt), ##__VA_ARGS__)
#define PRINT_TO_CONSOLE_RED(fmt, ...)    printf_P(PSTR(ANSI_COLOR_RED fmt ANSI_COLOR_NOR), ##__VA_ARGS__)
#define PRINT_TO_CONSOLE_GRE(fmt, ...)    printf_P(PSTR(ANSI_COLOR_GRE fmt ANSI_COLOR_NOR), ##__VA_ARGS__)
#define PRINT_TO_CONSOLE_YEL(fmt, ...)    printf_P(PSTR(ANSI_COLOR_YEL fmt ANSI_COLOR_NOR), ##__VA_ARGS__)
#define PRINT_TO_CONSOLE_BLU(fmt, ...)    printf_P(PSTR(ANSI_COLOR_BLU fmt ANSI_COLOR_NOR), ##__VA_ARGS__)
#define PRINT_TO_CONSOLE_PUR(fmt, ...)    printf_P(PSTR(ANSI_COLOR_PUR fmt ANSI_COLOR_NOR), ##__VA_ARGS__)
#define PRINT_TO_CONSOLE_CYA(fmt, ...)    printf_P(PSTR(ANSI_COLOR_CYA fmt ANSI_COLOR_NOR), ##__VA_ARGS__)
#define PRINT_TO_CONSOLE_CR               PRINT_TO_CONSOLE("\r\n")

// Separatore preformattato (puoi tenerlo se già usato)
#define DEF_PRINT_SEPARATOR               PRINT_TO_CONSOLE("*****************************************************\r\n")

// Opzionale: funzione da usare nel setup
static int Serial_putchar(char c, FILE*)
{
  Serial.write(c);
  return c;
}

#endif // _COLORED_PRINTF_H
