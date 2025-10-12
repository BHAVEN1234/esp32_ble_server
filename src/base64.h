#pragma once

#include <Arduino.h>
#include <stdlib.h>
#include <ctype.h>

inline bool isBase64(unsigned char c) {
  return (isalnum(c) || (c == '+') || (c == '/'));
}

int decode_base64(const unsigned char* input, int length, unsigned char* output) {
  const char* base64_chars = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  int i = 0, j = 0, in = 0;
  unsigned char char_array_4[4], char_array_3[3];

  while (length-- && (input[in] != '=') && isBase64(input[in])) {
    char_array_4[i++] = input[in++];
    if (i == 4) {
      for (i = 0; i < 4; i++)
        char_array_4[i] = strchr(base64_chars, char_array_4[i]) - base64_chars;

      char_array_3[0] = (char_array_4[0] << 2) + ((char_array_4[1] & 0x30) >> 4);
      char_array_3[1] = ((char_array_4[1] & 0xf) << 4) + ((char_array_4[2] & 0x3c) >> 2);
      char_array_3[2] = ((char_array_4[2] & 0x3) << 6) + char_array_4[3];

      for (i = 0; i < 3; i++)
        output[j++] = char_array_3[i];

      i = 0;
    }
  }

  if (i) {
    for (int k = i; k < 4; k++)
      char_array_4[k] = 0;

    for (int k = 0; k < 4; k++)
      char_array_4[k] = strchr(base64_chars, char_array_4[k]) - base64_chars;

    char_array_3[0] = (char_array_4[0] << 2) + ((char_array_4[1] & 0x30) >> 4);
    char_array_3[1] = ((char_array_4[1] & 0xf) << 4) + ((char_array_4[2] & 0x3c) >> 2);
    char_array_3[2] = ((char_array_4[2] & 0x3) << 6) + char_array_4[3];

    for (int k = 0; k < (i - 1); k++)
      output[j++] = char_array_3[k];
  }

  return j;
}
