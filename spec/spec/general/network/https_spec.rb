# frozen_string_literal: true

require "resolv"

# HTTPS on the device under test (see devices.rb) against the mock server with TLS (ECDHE-ECDSA,
# P-384): plain WiFiClientSecure for other servers, and for trmnl.app the resumable client that
# keeps its TLS session in RTC memory across deep sleep.

General.describe "HTTPS" do
  # A fresh device joined to `mock` through the portal, with the setup page's extra `fields`;
  # yields it asleep after its first refresh.
  def onboard(mock, *extra_args, **fields)
    sim(erase: true, extra_args: ["--offline", *extra_args]) do |s|
      s.wait(portal: true, timeout: 40)
      s.portal_enable_verbose_logging
      s.portal_connect("TRMNL-Sim", "any-password", server: mock.device_url, **fields)
      mock.wait_for_request("/api/display", timeout: 40)
      s.wait(state: "deep_sleep", timeout: 30)
      yield s
    end
  end

  # Wake the device (by its timer, or `wake`) and return the requests of that refresh.
  def refresh(s, mock, wake: s.method(:wake))
    n = mock.cursor
    mock.next_request("/api/display", timeout: 30) { wake.() }
    s.wait(state: "deep_sleep", timeout: 30)
    mock.requests.drop(n)
  end

  describe "OtherServer" do
    it "onboarding and refreshes over https", :smoke do
      device_mock(tls: true) do |mock|
        onboard(mock) do |s|
          # the setup logo (always the mock's BMP), then the default screen
          expect(mock.paths).to eq(["/api/setup", "/images/default.bmp", "/api/display", mock.image_path("default")])
          expect(mock.requests[2]).to have_header("Access-Token", mock.api_key)
          # a full handshake every time: only trmnl.app sessions are resumed
          expect(refresh(s, mock).map(&:tls_resumed).uniq).to eq([false])
        end
      end
    end
  end

  describe "TrmnlApp" do
    it "tls session is resumed across deep sleep" do
      device_mock(tls: true) do |mock|
        mock.device_host = "trmnl.app"
        onboard(mock, "--dns", "trmnl.app=10.0.2.2") do |s|
          # /api/setup and the setup logo use a plain client; /api/display's resumable client
          # starts the session the later requests resume
          expect(mock.requests.map { [_1.path, _1.tls_resumed] })
            .to eq([["/api/setup", false], ["/images/default.bmp", false], ["/api/display", false],
                    [mock.image_path("default"), true]])
          expect(refresh(s, mock).map(&:tls_resumed).uniq).to eq([true])
          # a power cycle loses RTC memory, and with it the session: full handshake
          first = refresh(s, mock, wake: s.method(:power_cycle)).first
          expect([first.path, first.tls_resumed]).to eq(["/api/display", false])
          expect(refresh(s, mock).map(&:tls_resumed).uniq).to eq([true])
        end
      end
    end

    # ResumableWiFiClientSecure::connect: on a real network, a connection to 0.0.0.0 (a DNS filter's
    # answer, or an IPv6 address after conversion) gets no reply for 15 s.
    describe "UnusableDnsAnswer", only_on: %w[TRMNL_X],
                                  why: "Arduino core 2 builds (trmnl) already refuse these answers" do
      # Onboards while trmnl.app resolves; returns the console of the next wake, run with `extra_args` and `faults`
      def console_of_wake(*extra_args, faults: {}, onboard_args: ["--dns", "trmnl.app=10.0.2.2"], **fields)
        device_mock(tls: true) do |mock|
          mock.device_host = "trmnl.app"
          Dir.mktmpdir do |tmp|
            asleep = File.join(tmp, "asleep.trmnlsave")
            onboard(mock, *onboard_args, **fields) { |s| s.save_point(asleep) }
            yield if block_given?
            sim(restore: asleep, extra_args: ["--offline", *extra_args]) do |s|
              s.set_net_faults(**faults)
              s.wake
              s.wait(console: /total awake time/, timeout: 120)
              s.console.join("\n")
            end
          end
        end
      end

      # A DNS server on the host that answers every name with the `records`; yields its port
      def dns_server(records)
        socket = UDPSocket.new.tap { _1.bind("127.0.0.1", 0) }
        server = Thread.new do
          loop do
            data, (_, port, host) = socket.recvfrom(512)
            reply = Resolv::DNS::Message.decode(data)
            reply.qr = reply.ra = 1
            reply.each_question do |name, type|
              records.grep(type).each { |record| reply.add_answer(name, 60, record) }
            end
            socket.send(reply.encode, 0, host, port)
          end
        end
        yield socket.addr[1]
      ensure
        server&.kill
        socket&.close
      end

      it "0.0.0.0 fails at once and is named in the stored error", :smoke do
        expect(console_of_wake("--dns", "trmnl.app=0.0.0.0"))
          .to match(/HTTP GET failed after 5 attempts: .*DNS answered 0\.0\.0\.0 for trmnl\.app/)
      end

      it "a failed lookup is not logged as an answer" do
        console = console_of_wake(faults: { dns: "nxdomain" })
        expect(console).to include("DNS Failed for 'trmnl.app'")
        expect(console).not_to include("DNS answered", "connect failed", "connect on fd")
      end

      # The simulator's own DNS never answers with IPv6: a static IP's DNS server can be ours.
      it "an ipv6 address fails at once" do
        records = [Resolv::DNS::Resource::IN::A.new("10.0.2.2")]
        dns_server(records) do |port|
          args = ["--host-port", "53=#{port}"]
          static_ip = { useStaticIP: true, staticIP: "10.0.2.15", gateway: "10.0.2.2", dns1: "10.0.2.2" }
          console = console_of_wake(*args, onboard_args: args, **static_ip) do
            records.replace([Resolv::DNS::Resource::IN::AAAA.new("2001:db8::1")])
          end
          expect(console).to include("DNS answered 2001:db8::1 for trmnl.app")
          expect(console).not_to include("connect failed", "connect on fd")
        end
      end
    end
  end
end
