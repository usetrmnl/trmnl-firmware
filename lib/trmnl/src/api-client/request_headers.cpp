#include <api-client/request_headers.h>
#include <trmnl_log.h>

HttpHeaderList buildDisplayHeaders(const ApiDisplayInputs &inputs) {
  HttpHeaderList headers;
  headers.push_back({"ID", inputs.macAddress});
  headers.push_back({"Content-Type", "application/json"});
  headers.push_back({"Update-Source", inputs.updateSource});
  headers.push_back({"Access-Token", inputs.apiKey});
  headers.push_back({"Refresh-Rate", String(inputs.refreshRate)});
  headers.push_back({"Battery-Voltage", String(inputs.batteryVoltage)});

  if (inputs.chargingStatus != ChargingStatus::UNKNOWN)
    headers.push_back({"Battery-Charging", String(inputs.chargingStatus == ChargingStatus::CHARGING ? "1" : "0")});

  if (inputs.usbStatus != UsbStatus::UNKNOWN)
    headers.push_back({"USB-Connected", inputs.usbStatus == UsbStatus::CONNECTED ? "true" : "false"});

#ifdef BOARD_TRMNL_X
  headers.push_back({"Battery-Count", String(inputs.batteryCount)});
  headers.push_back({"Percent-Charged", String(inputs.stateOfCharge)});
  headers.push_back({"Battery-Health", String(inputs.stateOfHealth)});
  headers.push_back({"Battery-Current", String(inputs.batteryCurrent)});
  headers.push_back({"Battery-Temp", String(inputs.batteryTemperature)});
  headers.push_back(
    {"Battery-Capacity", String(inputs.currentBatteryCapacity) + "/" + String(inputs.maxBatteryCapacity)});
  headers.push_back({"Gauge-SOC", String(inputs.gaugeSoc)});
  headers.push_back({"Gauge-Health", String(inputs.gaugeHealth)});
  headers.push_back({"Gauge-Capacity", String(inputs.gaugeCapacityRemain) + "/" + String(inputs.gaugeCapacityFull)});
#endif // BOARD_TRMNL_X
  headers.push_back({"FW-Version", inputs.firmwareVersion});
  if (inputs.firmwareCommit.length() > 0) headers.push_back({"FW-Commit", inputs.firmwareCommit});
  headers.push_back({"Model", String(inputs.model)});
  if (inputs.panelId.length() > 0) headers.push_back({"Panel-Rev", inputs.panelId});
  headers.push_back({"Image-Cached", inputs.imageCached ? "true" : "false"});
  headers.push_back({"Wake-Time", String(inputs.prevWakeTime)});
  headers.push_back({"Reset-Reason", inputs.resetReason});
  if (inputs.diagnostics.length() > 0) headers.push_back({"Diagnostics", inputs.diagnostics});
  headers.push_back({"RSSI", String(inputs.rssi)});
  if (inputs.wifiBand.length() > 0) headers.push_back({"WiFi-Band", inputs.wifiBand});
  headers.push_back({"Temperature-Profile", "true"});
  headers.push_back({"Width", String(inputs.displayWidth)});
  headers.push_back({"Height", String(inputs.displayHeight)});
  headers.push_back({"Log-Level", get_verbose_logging() ? "debug" : "info"});

  if (inputs.specialFunction != SF_NONE) {
    // "true" runs the function configured on the server; a name asks for that function
    char name[32];
    if (inputs.specialFunctionChosen && parseSpecialFunctionToStr(name, sizeof(name), inputs.specialFunction)) {
      headers.push_back({"special_function", name});
    } else {
      headers.push_back({"special_function", "true"});
    }
  }

  if (inputs.bleKey.length() > 0) {
    headers.push_back({"BLE-Key", inputs.bleKey});
    if (inputs.bleSessionId.length() > 0) headers.push_back({"BLE-Session-ID", inputs.bleSessionId});
  }
  return headers;
}

HttpHeaderList buildSetupHeaders(const ApiSetupInputs &inputs) {
  HttpHeaderList headers;
  headers.push_back({"ID", inputs.macAddress});
  headers.push_back({"Content-Type", "application/json"});
  headers.push_back({"FW-Version", inputs.firmwareVersion});
  headers.push_back({"Model", inputs.model});
  if (inputs.panelId.length() > 0) headers.push_back({"Panel-Rev", inputs.panelId});
  headers.push_back({"Width", String(inputs.displayWidth)});
  headers.push_back({"Height", String(inputs.displayHeight)});
  headers.push_back({"RSSI", String(inputs.rssi)});
  if (inputs.bleKey.length() > 0) {
    headers.push_back({"BLE-Key", inputs.bleKey});
    if (inputs.bleSessionId.length() > 0) headers.push_back({"BLE-Session-ID", inputs.bleSessionId});
  }
  return headers;
}

HttpHeaderList buildImageHeaders(const ApiDisplayInputs &inputs) {
  HttpHeaderList headers;
  headers.push_back({"ID", inputs.macAddress});
  headers.push_back({"Access-Token", inputs.apiKey});
  return headers;
}

HttpHeaderList buildLogHeaders(const ApiLogInputs &inputs) {
  HttpHeaderList headers;
  headers.push_back({"ID", inputs.macAddress});
  headers.push_back({"Accept", "application/json, */*"});
  headers.push_back({"Access-Token", inputs.apiKey});
  headers.push_back({"Content-Type", "application/json"});
  return headers;
}

String formatHeaders(const HttpHeaderList &headers) {
  String out;
  for (size_t i = 0; i < headers.size(); ++i) {
    if (i > 0) out += "\n";
    out += headers[i].first + ": " + headers[i].second;
  }
  return out;
}

String formatHeadersForLog(const HttpHeaderList &headers) {
  HttpHeaderList redacted = headers;
  for (auto &header : redacted)
    if (header.first.equalsIgnoreCase("BLE-Key") || header.first.equalsIgnoreCase("Access-Token"))
      header.second = "[REDACTED]";
  return formatHeaders(redacted);
}

void logHeaders(const HttpHeaderList &headers) { Log_info("Added headers:\n%s", formatHeadersForLog(headers).c_str()); }
