#pragma once
#if __has_include("../.codex-local/clip_key.h")
#define CLIP_BLE 1
void radioStart();
void radioLog(const char *line);
// -1: revoke control and clear all pending work, 0: idle, 1: command
int radioPoll(char (&line)[32]);
#else
#define CLIP_BLE 0
#endif
