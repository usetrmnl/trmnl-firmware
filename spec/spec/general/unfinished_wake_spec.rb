# frozen_string_literal: true

# A wake that never reaches deep sleep. The step it was in, kept in NVS from the panel draw
# (display_update_epaper, src/display.cpp) until deep sleep, is logged on the next boot (openPreferences,
# src/wake_init.cpp). The 20-minute awake time limit (an esp_timer, src/sleep_session.cpp) cannot run in
# light sleep, so the RTC watchdog resets the chip at 25 minutes (src/awake_watchdog.c).
General.describe "Unfinished wakes", only_on: %w[trmnl trmnl_4clr], why: "the OGs' bb_epaper draw on the ESP32-C3" do
  fixture(:dev) { ProvisionedDevice.new(build) }

  before { dev.reset }

  let(:report) { /Last wake stopped during panel draw \(reset reason (\d+)\)/ }

  def expect_report_sent(reason)
    log = dev.mock.wait_for_request("/api/log", timeout: 120)
    expect(log.body).to include("Last wake stopped during panel draw (reset reason #{reason})")
  end

  it "records the panel draw until deep sleep", :smoke do
    dev.boot do |s|
      s.wait(console: /Display refresh start/, timeout: 120)
      s.wait(state: "light_sleep", timeout: 60) # waiting on the panel's BUSY
      expect(s.preferences["wake_step"]).to eq("1")
      s.wait_for_deep_sleep(timeout: 120)
      expect(s.preferences).not_to have_key("wake_step")
    end
  end

  it "reports a draw that never reached deep sleep after a power cycle" do
    dev.boot do |s|
      s.wait_for_deep_sleep(timeout: 120)
      s.set_preference("wake_step", "u8", 1)
      s.power_cycle
      expect(s.wait_for_console(report, timeout: 60)).to match(report)
      expect_report_sent(1) # ESP_RST_POWERON
      s.wait_for_deep_sleep(timeout: 120)
      expect(s.preferences).not_to have_key("wake_step")
    end
  end

  # The lost wake-up leaves the chip in light sleep inside the draw (bbepWaitBusy light-sleeps while the
  # panel is busy), where neither esp_timer nor the interrupt and task watchdogs run. The simulator models
  # light_sleep_no_wake on the ESP32-C3.
  it "resets a wake stuck in light sleep from the rtc watchdog" do
    dev.boot do |s|
      s.wait(console: /Display refresh start/, timeout: 120)
      s.set_faults(light_sleep_no_wake: true)
      s.wait(state: "light_sleep", timeout: 60)
      s.set_faults(light_sleep_no_wake: nil) # this light sleep has already lost its wake-ups
      boots = s.status["boot_count"]
      s.wait(min_boots: boots + 1, timeout: 300)
      expect(s.status["sim_time_s"]).to be > 25 * 60
      expect(s.wait_for_console(report, timeout: 60)).to match(report)
      expect_report_sent(7) # ESP_RST_WDT
      s.wait_for_deep_sleep(timeout: 120)
    end
  end
end
