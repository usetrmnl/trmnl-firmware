# frozen_string_literal: true

RSpec.describe "TRMNL X BLE provisioning OTA", env: "TRMNL_X" do
  include_context "BLE pairing"

  context "on 2.4 GHz" do
    include_examples "BLE provisioning OTA"
  end

  context "on the 5 GHz modem" do
    let(:pairing_ssid) { "TRMNL-Sim-5G" }

    include_examples "BLE provisioning OTA"
  end
end
