# frozen_string_literal: true

RSpec.describe "TRMNL X BLE management from the menu", env: "TRMNL_X" do
  fixture(:shipped) { TrmnlX::ShippedX.new }
  fixture(:dev) { TrmnlX::ProvisionedX.new(shipped) }

  include_context "provisioned X"

  def menu_connection(s)
    identity = JSON.parse(s.preferences.fetch("ble_identity"))
    central = TrmnlSim::Bluetooth.new(s)
    session = TrmnlSim::Security1.new(central, session: identity.fetch("sid"), proof: identity.fetch("pop"))
    [central, session]
  end

  it "advertises without a phone beacon, holds the menu open and resumes it after disconnect" do
    dev.boot_asleep do |s|
      s.wait_for_deep_sleep
      s.set_preference("verbose_log", "u8", 1)
      TrmnlX.open_settings_menu(s)
      central, session = menu_connection(s)
      expect(session.command("wifi_list")).to include("error" => "hold_required")
      expect(session.command("wake_hold")).not_to have_key("error")
      expect(session.command("wifi_list").fetch("saved_networks")).not_to be_empty
      until_time = s.status.fetch("sim_time_s") + 16
      eventually("management did not stay active past the menu timeout", within: 30, every: 0.1) do
        expect(session.command("wake_hold")).not_to have_key("error")
        s.status.fetch("sim_time_s") >= until_time
      end
      c = s.status.fetch("console_total")
      central.disconnect
      s.wait(console: /management disconnected; returning to menu/, since: c, timeout: 10)
      TrmnlX.menu_tap(s, "right", /Diagnostics\.\.\. -> Wi-Fi & Settings/)
      central, session = menu_connection(s)
      expect(session.command("wifi_list")).to include("error" => "hold_required")
      expect(session.command("wake_hold")).not_to have_key("error")
      central.disconnect
      s.wait(console: /management disconnected; returning to menu/, timeout: 10)
      TrmnlX.menu_tap(s, "left", /Wi-Fi & Settings\.\.\. -> Diagnostics/)
      TrmnlX.menu_tap(s, "left", /Diagnostics\.\.\. -> Back/)
      TrmnlX.menu_tap(s, "center", /chose Back/, screen: true)
      TrmnlX.menu_tap(s, "left", /Next Screen -> Close/)
      s.touch("center", ms: 150)
      s.wait(state: "deep_sleep", timeout: 30)
      expect(s.status.dig("bluetooth", "initialized")).to be(false)
      expect(dev.mock.paths).not_to include("/api/display")
    end
  end

  it "stops BLE when an unattended menu times out" do
    dev.boot_asleep do |s|
      s.wait_for_deep_sleep
      s.set_preference("verbose_log", "u8", 1)
      TrmnlX.open_settings_menu(s)
      expect(s.status.dig("bluetooth", "advertising")).to be(true)
      s.wait(state: "deep_sleep", timeout: 30)
      expect(s.status.dig("bluetooth", "initialized")).to be(false)
    end
  end

  it "returns to the menu when the phone releases management without disconnecting" do
    dev.boot_asleep do |s|
      s.wait_for_deep_sleep
      s.set_preference("verbose_log", "u8", 1)
      TrmnlX.open_settings_menu(s)
      central, session = menu_connection(s)
      expect(session.command("wake_hold")).not_to have_key("error")
      expect(session.command("wake_release")).not_to have_key("error")
      expect(session.command("wifi_list")).to include("error" => "hold_required")
      TrmnlX.menu_tap(s, "right", /Diagnostics\.\.\. -> Wi-Fi & Settings/)
      expect(session.command("wake_hold").fetch("wake_hold_remaining_ms")).to be_positive
      expect(session.command("wifi_list").fetch("saved_networks")).not_to be_empty
      expect(session.command("wake_release")).not_to have_key("error")
      central.disconnect
      s.wait(state: "deep_sleep", timeout: 30)
      expect(s.status.dig("bluetooth", "initialized")).to be(false)
    end
  end
end
