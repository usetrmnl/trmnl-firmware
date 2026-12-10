# frozen_string_literal: true

# src/panel_power_check.cpp: on the factory first boot the board waits 5 s for the flasher to send
# "panel_check" on serial, then runs up to 30 panel power-ups and prints PASS or FAIL to serial.

RSpec.describe "TRMNL X panel power check", env: "TRMNL_X" do
  prompt = /Send "panel_check" to run the panel power check/

  fixture(:shipped) { TrmnlX::ShippedX.new }

  it "does not run when the flasher sends nothing, so the board goes on to the modem flash" do
    TrmnlX.sim(erase: true, faults: { panel_busy_stuck: true }) do |s|
      s.wait_for_console(/Waiting for USB plug-off to enter shipment mode/, timeout: 300)
      expect(s.console(0).join("\n")).not_to match(/Panel power check/)
    end
  end

  it "passes a board whose panel powers up on every try when the flasher asks" do
    TrmnlX.sim(erase: true) do |s|
      s.wait_for_console(prompt)
      s.serial_write("panel_check\n")
      expect(s.wait_for_console(/Panel power check (PASS|FAIL)/, timeout: 300))
        .to match(/PASS  slowest \d+ ms, 0 of 30 tries timed out/)
    end
  end

  it "fails a board whose panel powers up on every try, but too slowly to finish in 3 minutes" do
    TrmnlX.sim(erase: true, faults: { panel_power_good_delay_ms: 10_000 }) do |s|
      s.wait_for_console(prompt)
      s.serial_write("panel_check\n")
      expect(s.wait_for_console(/Panel power check (PASS|FAIL)/, timeout: 600)).to include("FAIL")
    end
  end

  # A charger or a dock is no USB host, so the board must not wait for a flasher: in the 5 s it would,
  # a dock reads as "ready to ship, unplug" and the board never gets to the setup portal.
  it "does not wait without a USB host, so a shipped board docked 2 s after power-on gets to the portal" do
    shipped.boot(faults: { usb_host_absent: true }) do |s|
      s.pass(2)
      s.dock(true)
      expect(s.pass(20)["portal_url"]).not_to be_nil
    end
  end
end
