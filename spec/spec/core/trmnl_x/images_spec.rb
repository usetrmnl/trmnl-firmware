# frozen_string_literal: true

require "digest"

# Image formats on the TRMNL X (1872x1404, 16 gray levels): PNG depths, portrait images,
# JPEG, BMP, and the image cache.

data_dir = File.join(Builds::HERE, "data")
w = 1872
h = 1404

RSpec.describe "TRMNL X images", env: "TRMNL_X" do
  fixture(:shipped) { TrmnlX::ShippedX.new }
  fixture(:dev) { TrmnlX::ProvisionedX.new(shipped) }

  before { dev.reset }

  # `text` in gray level `black` on `white`.
  def levels(black, white, text = "7")
    px = TrmnlX.digits(text)
    ->(x, y) { px.(x, y).zero? ? black : white }
  end

  # Serve `data` as the next screen's image_url, wake the device (asleep) to show it, and yield
  # the simulator once it is back asleep; returns the block's value.
  def show(name, data, content_type, timeout: 15)
    m = dev.mock
    url = m.set_file("/img/#{name}", content_type, data)
    m.display = { image_url: url, filename: format("plugin-%06d-1000", name.hash.abs % 999_999), refresh_rate: 300 }
    dev.boot_asleep do |s|
      s.wait(state: "deep_sleep", timeout: 15)
      s.wake
      m.wait_for_request("/img/#{name}", timeout: 15)
      st = s.wait(state: "deep_sleep", timeout:, settle_ms: 300)["status"]
      expect(st["state"]).not_to eq("halted")
      yield s if block_given?
    end
  end

  describe "XPng" do
    [[2, 3, "gray4.png"], [8, 255, "gray8.png"]].each do |bits, white, name|
      it "#{bits}bit png" do
        level = levels(0, white)
        show(name, TrmnlSim::Images.png_image(level, w, h, bits:), "image/png") do |s|
          expect(s).to show_image(TrmnlSim::Images.expected_gray(level, w, h, bits:), tolerance: 64, max_ratio: 0.001)
        end
      end
    end

    it "png one pixel narrower than the panel is drawn, not turned (#724)" do
      level = levels(0, 255)
      show("narrow.png", TrmnlSim::Images.png_image(level, w - 1, h, bits: 8), "image/png") do |s|
        expect(s).to show_image(TrmnlSim::Images.expected_gray(level, w, h, bits: 8), tolerance: 64, max_ratio: 0.001)
      end
    end

    { 1 => 1, 4 => 15, 8 => 255 }.each do |bits, white|
      it "#{bits}bit png smaller than the panel is drawn on white" do
        iw = (w / 2) + 3 # odd and not a multiple of 8, so the last byte of each line is part padding
        ih = h / 2
        level = levels(0, white)
        padded = ->(x, y) { x < iw && y < ih ? level.(x, y) : white }
        show("small#{bits}.png", TrmnlSim::Images.png_image(level, iw, ih, bits:), "image/png") do |s|
          expect(s).to show_image(TrmnlSim::Images.expected_gray(padded, w, h, bits:), tolerance: 64, max_ratio: 0.001)
        end
      end
    end

    { 1 => 1, 4 => 15 }.each do |bits, white|
      it "portrait #{bits}bit png taller than the panel is cropped" do
        px = TrmnlX.digits("7")
        level = ->(x, y) { y < w && px.(y, h - 1 - x).zero? ? 0 : white }
        upright = ->(x, y) { px.(x, y).zero? ? 0 : white }
        show("tall_portrait#{bits}.png", TrmnlSim::Images.png_image(level, h, w + 128, bits:), "image/png") do |s|
          expect(s).to show_image(TrmnlSim::Images.expected_gray(upright, w, h, bits:), tolerance: 64, max_ratio: 0.001)
        end
      end

      it "portrait #{bits}bit png" do
        px = TrmnlX.digits("7")
        level = ->(x, y) { px.(y, h - 1 - x).zero? ? 0 : white }
        upright = ->(x, y) { px.(x, y).zero? ? 0 : white }
        show("portrait#{bits}.png", TrmnlSim::Images.png_image(level, h, w, bits:), "image/png") do |s|
          expect(s).to show_image(TrmnlSim::Images.expected_gray(upright, w, h, bits:), tolerance: 64, max_ratio: 0.001)
        end
      end
    end
  end

  describe "XModemDownload" do
    it "long url slow download" do
      # An image URL too long for AT+HTTPCLIENT goes through AT+HTTPURLCFG; at 4 kB/s the
      # download takes a few seconds, so the modem driver reports its progress.
      m = dev.mock
      m.set_fault("/img/*", rate: 4000)
      name = "long-#{'x' * 240}.png"
      expected = m.set_png("tmp", TrmnlX.digits("4"))
      # (The driver's Serial lines aren't in a production build's log.)
      show(name, m.images.delete("tmp.png"), "image/png") do |s|
        expect(s).to show_image(expected, tolerance: 64, max_ratio: 0)
      end
    end
  end

  describe "XModemLimits" do
    it "image larger than the download buffer" do
      # MAX_IMAGE_SIZE is 750000 bytes on the X; the modem download stops past it.
      # (It is downloaded, and refused, 5 times: a too-big file is retried like any error.)
      # (The error log isn't submitted: on 5 GHz only the modem is connected, and stored
      # logs go out over the S3's own WiFi.)
      console = show("huge.png", "\0".b * 800_000, "image/png", timeout: 120) { |s| s.console(0).join("\n") }
      expect(console).not_to include("Guru Meditation")
      expect(console).to include("HTTPS_IMAGE_FILE_TOO_BIG - file size too big: more than 750000 bytes")
    end

    it "empty image" do
      console = show("empty.png", "".b, "image/png") { |s| s.console(0).join("\n") }
      # The modem driver treats a response without data as a failed request, so this never
      # gets to finishBody()'s "No data received" either.
      expect(console).to include("HTTPS_RESPONSE_CODE_INVALID - modem HTTP status -1, 0 bytes received")
    end
  end

  describe "XJpeg" do
    it "jpeg is dithered to 16 grays" do
      show("five.jpg", File.binread(File.join(data_dir, "x_five_1872x1404.jpg")), "image/jpeg") do |s|
        expect(s).to show_image(TrmnlSim::Images.expected_gray(levels(0, 1, "5"), w, h), tolerance: 96, max_ratio: 0.05)
      end
    end
  end

  describe "XCache" do
    it "does not display or cache a PNG with a valid header and an incomplete pixel stream" do
      m = dev.mock
      pixels = levels(0, 1)
      png = TrmnlSim::Images.png_image(pixels, w, h, bits: 1)
      url = m.set_file("/img/repair.png", "image/png", png.byteslice(0, png.bytesize / 2))
      m.display = { image_url: url, filename: "plugin-repair", refresh_rate: 300 }
      dev.boot_asleep do |s|
        s.wait(state: "deep_sleep", timeout: 15)
        before = s.status["display_refreshes"]
        m.next_request("/img/repair.png", timeout: 15) { s.wake }
        s.wait(state: "deep_sleep", timeout: 20, settle_ms: 300)
        expect(s.status["display_refreshes"]).to eq(before)
        m.set_file("/img/repair.png", "image/png", png)
        m.next_request("/img/repair.png", timeout: 15) { s.wake }
        s.wait(state: "deep_sleep", timeout: 20, settle_ms: 300)
        expect(s).to show_image(TrmnlSim::Images.expected_gray(pixels, w, h, bits: 1), tolerance: 64, max_ratio: 0)
      end
    end

    it "rejects a valid PNG under another image's SHA-256 and retries that exact filename" do
      m = dev.mock
      pixels = levels(0, 1)
      png = TrmnlSim::Images.png_image(pixels, w, h, bits: 1)
      wrong = TrmnlSim::Images.png_image(levels(0, 1, "5"), w, h, bits: 1)
      url = m.set_file("/img/hashed.png", "image/png", wrong)
      m.display = { image_url: url, filename: "#{Digest::SHA256.hexdigest(png)}.png", refresh_rate: 300 }
      dev.boot_asleep do |s|
        s.wait(state: "deep_sleep", timeout: 15)
        before = s.status["display_refreshes"]
        m.next_request("/img/hashed.png", timeout: 15) { s.wake }
        s.wait(state: "deep_sleep", timeout: 20, settle_ms: 300)
        expect(s.status["display_refreshes"]).to eq(before)
        m.set_file("/img/hashed.png", "image/png", png)
        m.next_request("/img/hashed.png", timeout: 15) { s.wake }
        s.wait(state: "deep_sleep", timeout: 20, settle_ms: 300)
        expect(s).to show_image(TrmnlSim::Images.expected_gray(pixels, w, h, bits: 1), tolerance: 64, max_ratio: 0)
      end
    end

    it "same image again is not downloaded or redrawn" do
      m = dev.mock
      m.set_png("one", TrmnlX.digits("1"))
      m.display = { image: "one", refresh_rate: 300 }
      dev.boot_asleep do |s|
        s.wait(state: "deep_sleep", timeout: 15)
        s.wake
        m.wait_for_request("/images/one.png", timeout: 15)
        s.wait(state: "deep_sleep", timeout: 15, settle_ms: 300)
        refreshes = s.status["display_refreshes"]
        n = m.cursor
        m.next_request("/api/display", timeout: 15) { s.wake }
        s.wait(state: "deep_sleep", timeout: 15, settle_ms: 300)
        expect(m.paths.drop(n)).to eq(["/api/display"])
        expect(s.status["display_refreshes"]).to eq(refreshes)
      end
    end

    it "redraws a cached image that an error screen covered" do
      m = dev.mock
      m.set_png("one", TrmnlX.digits("1"))
      m.display = { image: "one", refresh_rate: 300 }
      dev.boot_asleep do |s|
        s.wait(state: "deep_sleep", timeout: 15)
        s.wake
        m.wait_for_request("/images/one.png", timeout: 15)
        s.wait(state: "deep_sleep", timeout: 15, settle_ms: 300)
        m.display = { image_url: "#{m.device_url}/img/missing.png", filename: "plugin-two", refresh_rate: 300 }
        c = s.status["console_total"]
        m.next_request("/img/missing.png", timeout: 15) { s.wake }
        s.wait(console: /Image download failed/, since: c, timeout: 15)
        s.wait(state: "deep_sleep", timeout: 15, settle_ms: 300)
        refreshes = s.status["display_refreshes"]
        m.display = { image: "one", refresh_rate: 300 }
        m.next_request("/api/display", timeout: 15) { s.wake }
        s.wait(state: "deep_sleep", timeout: 15, settle_ms: 300)
        expect(s.status["display_refreshes"]).to be > refreshes
      end
    end
  end

  # The server's missing_clock_fix setting is saved on a draw (save_missing_clock_fix_from_api) and
  # passed to FastEPD's initPanel by display_init on the next wake (src/display.cpp).
  describe "XMissingClockFix" do
    it "is off until the server turns it on, then on from the next wake" do
      level = levels(0, 255)
      png = TrmnlSim::Images.png_image(level, w, h, bits: 8)
      expected = TrmnlSim::Images.expected_gray(level, w, h, bits: 8)
      show("clock_off.png", png, "image/png") do |s|
        expect(s.preferences).not_to have_key("clock_fix")
        url = dev.mock.set_file("/img/clock_on.png", "image/png", png)
        dev.mock.display = { image_url: url, filename: "plugin-000002-1000", refresh_rate: 300,
                             missing_clock_fix: true }
        c = s.status["console_total"]
        s.wake
        s.wait(console: /Missing clock fix: off/, since: c, timeout: 15)
        s.wait(console: /Saving missing clock fix \(on\)/, since: c, timeout: 30)
        s.wait(state: "deep_sleep", timeout: 30, settle_ms: 300)
        expect(s.preferences.fetch("clock_fix")).to eq("1")
        c = s.status["console_total"]
        s.wake
        s.wait(console: /Missing clock fix: on/, since: c, timeout: 15)
        s.wait(state: "deep_sleep", timeout: 30, settle_ms: 300)
        expect(s).to show_image(expected, tolerance: 64, max_ratio: 0.001)
      end
    end
  end
end
