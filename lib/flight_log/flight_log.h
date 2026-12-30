#pragma once
#include <Arduino.h>

void init_Flight_Log();
void set_Logging_Aktif(bool aktif);
bool is_Logging_Aktif();
void clear_Flight_Log();
void update_Flight_Log();          // panggil di loop() (bukan di ISR)
void handle_Web_Log_Routes();      // daftarkan endpoint web
void loop_Web_Log();               // panggil server.handleClient()
