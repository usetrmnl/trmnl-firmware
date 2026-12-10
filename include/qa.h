float measureVoltageAverage();

float measureTemperatureAverage();

bool startQA();

void testLoadScreen();

void testResultScreen(bool result);

bool checkIfAlreadyPassed();

void savePassedTest();

bool checkIfAlreadyShipped();

bool saveShipmentDone();

bool clearShipmentStatus();

bool checkIfShipmentStarted();

bool saveShipmentStarted();

bool checkIfModemFlashed();

bool saveModemFlashed();

// trmnl.com/flash writes qa/web_flash into NVS next to the firmware; the warehouse flasher does not.
bool checkIfFlashedFromWeb();

bool enableShipmentMode();
