# frozen_string_literal: true

# Arduino core 3's hostByName reports a DNS filter's 0.0.0.0 answer as success, so a plain
# WiFiClient / WiFiClientSecure would sit through the connect timeout. These paths are the
# ones ResumableWiFiClientSecure does not cover (see https_spec.rb for the trmnl.app client):
# /api/setup, image downloads from other hosts, plain http, and 307/308 redirect hops.
#
# The simulator refuses a connection to 0.0.0.0 at once, while a real network leaves it
# unanswered. The examples check the log line, not the wait.

General.describe "DNS zero address" do
  # A DNS filter blocks a name by answering 0.0.0.0. Core 2 builds (trmnl) already refuse that
  # answer in hostByName, so the new log line is only reached on core 3.
  only_x = { only_on: %w[TRMNL_X], why: "Arduino core 2 builds (trmnl) already refuse a 0.0.0.0 answer" }

  def expect_dns_filter_log(s, host)
    s.wait(console: /DNS answered 0\.0\.0\.0 for #{Regexp.escape(host)}/, timeout: 90)
    expect(s.console.join("\n")).to match(/DNS answered 0\.0\.0\.0 for #{Regexp.escape(host)}: a DNS filter/)
  end

  describe "Setup" do
    it "https /api/setup fails at once when DNS answers 0.0.0.0", **only_x do
      device_mock(tls: true) do |mock|
        mock.device_host = "setup-blocked.test"
        sim(erase: true, extra_args: ["--offline", "--dns", "setup-blocked.test=0.0.0.0"]) do |s|
          s.wait(portal: true, timeout: 40)
          s.portal_enable_verbose_logging
          s.portal_connect("TRMNL-Sim", "any-password", server: mock.device_url)
          expect_dns_filter_log(s, "setup-blocked.test")
          expect(mock.paths).to eq([])
        end
      end
    end

    it "plain http /api/setup fails at once when DNS answers 0.0.0.0", **only_x do
      device_mock(tls: false) do |mock|
        mock.device_host = "http-blocked.test"
        sim(erase: true, extra_args: ["--offline", "--dns", "http-blocked.test=0.0.0.0"]) do |s|
          s.wait(portal: true, timeout: 40)
          s.portal_enable_verbose_logging
          s.portal_connect("TRMNL-Sim", "any-password", server: mock.device_url)
          expect_dns_filter_log(s, "http-blocked.test")
          expect(mock.paths).to eq([])
        end
      end
    end
  end

  describe "Downloads" do
    fixture(:dev) { ProvisionedDevice.new(build) }

    before { dev.reset }

    it "image host blocked by DNS fails at once", **only_x do
      host = "cdn-blocked.test"
      dev.mock.display = { image_url: "https://#{host}/image.bmp", filename: "plugin-cccccc-1", refresh_rate: 300 }
      dev.boot_asleep(extra_args: ["--dns", "#{host}=0.0.0.0"]) do |s|
        s.wake
        expect_dns_filter_log(s, host)
        s.wait(state: "deep_sleep", timeout: 90)
      end
    end

    it "307 redirect to a blocked host fails at once", **only_x do
      host = "redirect-blocked.test"
      dev.mock.set_fault("/api/display", redirect: "http://#{host}/api/display", status: 307, times: 1)
      dev.boot_asleep(extra_args: ["--dns", "#{host}=0.0.0.0"]) do |s|
        s.wake
        expect_dns_filter_log(s, host)
        s.wait(state: "deep_sleep", timeout: 90)
      end
    end
  end
end
