# frozen_string_literal: true

RSpec.shared_context "BLE pairing" do
  let(:pairing_ssid) { "TRMNL-Sim" }

  def advertised(s)
    eventually("firmware did not advertise", within: 30, every: 0.05) do
      s.status.dig("bluetooth", "advertising")
    end
  end

  def connect(s)
    central = nil
    # Status snapshots can still show the previous advertisement while the guest
    # processes disconnect. A phone also retries until advertising resumes.
    eventually("BLE did not become connectable", within: 5, every: 0.05) do
      central = TrmnlSim::Bluetooth.new(s)
    rescue TrmnlSim::Error => e
      raise unless e.message.include?("device is not connectable")

      false
    end
    central
  end

  def authenticate(s)
    advertised(s)
    identity = JSON.parse(s.preferences.fetch("ble_identity"))
    central = connect(s)
    [central, TrmnlSim::Security1.new(central, session: identity.fetch("sid"), proof: identity.fetch("pop")), identity]
  end

  def pairing_server(**options)
    device_mock(tls: true) do |mock|
      host = "trmnl.app"
      sim(erase: true, extra_args: ["--offline", "--dns", "#{host}=10.0.2.2"],
          host_ports: { 443 => mock.port }, **options) { |s| yield s, mock }
    end
  end

  def ready_code(session)
    reply = nil
    eventually("setup did not produce a code", within: 45, every: 0.1) do
      reply = session.command("status", attempt: 1)
      reply["state"] == "code_ready"
    end
    reply
  end
end

RSpec.shared_examples "BLE provisioning OTA" do
  def provision_for_ota(s, mock)
    firmware = File.binread(File.join(build, "firmware.bin"))
    url = mock.set_file("/firmware.bin", "application/octet-stream", firmware)
    mock.display_queue = [{ update_firmware: true, firmware_url: url }]
    central, session, identity = authenticate(s)
    session.command("configure", attempt: 1, ssid: pairing_ssid, password: "password")
    s.set_portal_client(false)
    expect(ready_code(session)).to include("friendly_id" => mock.friendly_id, "attempt" => 1)
    expect(s.preferences).to include("ble_pending" => "1")
    [central, session, identity]
  end

  def expect_provisioning_saved(s, mock, identity)
    expect(JSON.parse(s.preferences.fetch("ble_identity"))).to eq(identity)
    expect(s.preferences).to include("api_key" => mock.api_key, "friendly_id" => mock.friendly_id)
    expect(s.preferences("wificaptive").values).to include(pairing_ssid, "password")
    expect(mock.paths.count("/api/setup")).to eq(1)
  end

  it "acknowledges the code before OTA and retains credentials in the new firmware" do
    pairing_server do |s, mock|
      mock.set_fault("/firmware.bin", body_delay: 0.1)
      central, session, identity = provision_for_ota(s, mock)
      expect(mock.paths).not_to include("/firmware.bin")
      expect(session.command("ack_code", attempt: 1)).to include("state" => "handed_off")
      mock.wait_for_request("/firmware.bin", timeout: 30)
      s.wait(state: "deep_sleep", display_idle: true, timeout: 45)
      expect(s.status.fetch("boot_count")).to eq(2)
      expect(Flash.boot_slot(File.binread(s.flash))).to eq(Flash.ota_slot_label(File.binread(s.flash), 1))
      expect_provisioning_saved(s, mock, identity)
      expect(s.preferences).not_to have_key("ble_pending")
      expect(s.status.dig("bluetooth", "initialized")).to be(false)
      expect { central.endpoint(TrmnlSim::Bluetooth::CONTROL, "stale") }.to raise_error(TrmnlSim::Error)
    end
  end

  it "resumes an unacknowledged code after OTA without reprovisioning Wi-Fi" do
    pairing_server do |s, mock|
      central, _, identity = provision_for_ota(s, mock)
      central.disconnect
      mock.wait_for_request("/firmware.bin", timeout: 30)
      eventually("OTA did not reboot", within: 45) { s.status.fetch("boot_count") == 2 }
      _, resumed, = authenticate(s)
      expect(ready_code(resumed)).to include("friendly_id" => mock.friendly_id, "attempt" => 1)
      expect_provisioning_saved(s, mock, identity)
      expect(s.preferences).to include("ble_pending" => "1")
      expect(resumed.command("ack_code", attempt: 1)).to include("state" => "handed_off")
      s.wait(state: "deep_sleep", timeout: 30)
      expect(s.preferences).not_to have_key("ble_pending")
    end
  end

  it "recovers an unacknowledged code after an interrupted firmware download" do
    pairing_server do |s, mock|
      mock.set_fault("/firmware.bin", truncate: 0)
      central, _, identity = provision_for_ota(s, mock)
      central.disconnect
      mock.wait_for_request("/firmware.bin", timeout: 30)
      s.wait(state: "deep_sleep", timeout: 45)
      expect(s.status.fetch("boot_count")).to eq(1)
      expect_provisioning_saved(s, mock, identity)
      s.wake
      _, resumed, = authenticate(s)
      expect(ready_code(resumed)).to include("friendly_id" => mock.friendly_id, "attempt" => 1)
      expect(resumed.command("ack_code", attempt: 1)).to include("state" => "handed_off")
      s.wait(state: "deep_sleep", timeout: 30)
      expect(mock.paths.count("/firmware.bin")).to eq(1)
      expect(s.preferences).not_to have_key("ble_pending")
    end
  end

  it "retains the code and original firmware after power loss during OTA flash programming" do
    pairing_server do |s, mock|
      s.arm_power_loss("ota_1", op: "program", nth: 200, cut: "torn")
      central, _, identity = provision_for_ota(s, mock)
      central.disconnect
      s.wait_for_console(/\[sim\] power lost: program #200/, timeout: 45)
      eventually("power loss did not restart the device", within: 30) { s.status.fetch("boot_count") == 2 }
      _, resumed, = authenticate(s)
      expect(ready_code(resumed)).to include("friendly_id" => mock.friendly_id, "attempt" => 1)
      expect_provisioning_saved(s, mock, identity)
      expect(Flash.boot_slot(File.binread(s.flash))).to eq(Flash.ota_slot_label(File.binread(s.flash), 0))
      expect(resumed.command("ack_code", attempt: 1)).to include("state" => "handed_off")
      s.wait(state: "deep_sleep", timeout: 30)
      expect(s.preferences).not_to have_key("ble_pending")
    end
  end
end
