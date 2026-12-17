#pragma once

enum ButtonPressResult { LongPress, DoubleClick, ShortPress, SoftReset, NoAction };
constexpr const char *ButtonPressResultNames[] = {"LongPress", "DoubleClick", "ShortPress", "SoftReset", "NoAction"};
static_assert(sizeof(ButtonPressResultNames) / sizeof(ButtonPressResultNames[0]) == NoAction + 1,
              "one name per ButtonPressResult, in enum order");

// hold_dialog: fill a progress bar while a press is held, then show what releasing or holding on will do
// once it's held long enough to open the settings portal (boards with the OG's panel)
ButtonPressResult read_button_presses(bool hold_dialog = false);

ButtonPressResult read_long_press();

// What a wake by the button does on boards with a physical button (the X uses its touch bar).
bool button_wake_act(ButtonPressResult button);
void button_wake_run_special_function(void);
