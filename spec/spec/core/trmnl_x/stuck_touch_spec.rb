# frozen_string_literal: true

# A touch bar pad that reports a touch and never lets go kept 1.8.20 X devices awake until the
# battery was empty (touchbar_stay_awake resets its idle timer on every held touch).
RSpec.describe "TRMNL X stuck touch", env: "TRMNL_X" do
  fixture(:shipped) { TrmnlX::ShippedX.new }
  fixture(:dev) { TrmnlX::ProvisionedX.new(shipped) }

  include_context "provisioned X"

  it "a touch held for 25 minutes does not keep the X awake" do
    boot_two_images do |s|
      n = dev.mock.cursor
      dev.mock.next_request("/api/display", timeout: 30) { s.touch("right", ms: 150) }
      s.touch_down("left")
      s.pass(25 * 60, timeout: 1200)
      displays = dev.mock.instance_variable_get(:@requests).drop(n).select { _1.path == "/api/display" }
      displays.each { |r| puts %w[Update-Source Wake-Time Reset-Reason].map { r.headers[_1] }.join(" ") }
      expect(displays.map { _1.headers["Reset-Reason"] }).to include("ESP_RST_PANIC")
    end
  end
end
