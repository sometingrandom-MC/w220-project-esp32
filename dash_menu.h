#pragma once
#include <stdint.h>

// Our own pages on the dash's nav page (top line 20 characters, big line 10 characters).
// Up/down on the steering wheel flip pages while the nav page shows; answer runs a page's action.
void dashMenuLoop();                               // call from loop(), after canPoll()
void dashMenuSetChangeHandler(void (*handler)());  // called after the menu changes something (e.g. inverter mode), to update BLE
