# frozen_string_literal: true

require "zlib"

# Images the filesystem can never hold. downloadAndShow (display_session.cpp) writes each new image
# to flash under its plugin's filename after drawing it; writeImageToFile (filesystem.cpp) skips one
# bigger than the whole filesystem, where the write would run out of space and format it, losing
# every cached image.
General.describe "Image cache" do
  fixture(:dev) { ProvisionedDevice.new(build) }

  before { dev.reset }

  # A 1-bit PNG of `text` at the panel's size, padded to `size` bytes with an ancillary chunk after
  # the image data, which PNGdec never reads (DecodePNG stops after the last row).
  def padded_png(text, size)
    px = panel_number(text)
    data = TrmnlSim::Images.png_image(->(x, y) { px.(x, y) ? 0 : 1 }, device.width, device.height)
    return data unless size

    body = "paDd".b + ("\0".b * (size - data.bytesize - 12))
    pad = [body.bytesize - 4].pack("N") + body + [Zlib.crc32(body)].pack("N")
    data.byteslice(0, data.bytesize - 12) + pad + data.byteslice(-12, 12)
  end

  # Make the next /api/display answers point at a PNG (padded to `size` bytes, if given) under a
  # plugin filename of its own; returns that display response and the image's path.
  def serve(name, size = nil)
    path = "/img/#{name}.png"
    url = dev.mock.set_file(path, "image/png", padded_png(name[-1], size))
    uid = Digest::SHA1.hexdigest(name)[0, 6]
    dev.mock.display = { image_url: url, filename: "plugin-#{uid}-#{Time.now.to_i}", refresh_rate: 300 }
    [dev.mock.display.dup, path]
  end

  # Show `display`: wake the sleeping device and return the paths it requested.
  def show(s, display)
    n = dev.mock.cursor
    dev.mock.display = display
    dev.mock.next_request("/api/display", timeout: 90) { s.wake }
    s.wait(state: "deep_sleep", display_idle: true, timeout: 90, settle_ms: 200)
    dev.mock.paths.drop(n)
  end

  it "skips an image bigger than the filesystem and keeps the cached ones",
     only_on: %w[seeed_reTerminal_E1001 seeed_reTerminal_E1002 WAVESHARE_397 TRMNL_7inch5_OG_DIY_Kit_6CLR],
     why: "the boards that take images bigger than their filesystem: BOARD_HAS_PSRAM (750000 bytes) on " \
          "min_spiffs.csv's 256 KB SPIFFS" do
    small, path = serve("small-1")
    dev.boot do |s|
      dev.mock.wait_for_request(path, timeout: 90)
      s.wait(state: "deep_sleep", display_idle: true, timeout: 90)
      since = s.status["console_total"]

      big, big_path = serve("big-2", 300_000)
      expect(show(s, big)).to eq(["/api/display", big_path])
      lines = s.console(since)
      expect(lines.grep(/Not caching/)).not_to be_empty
      expect(lines.grep(/Erasing FS|File writing ERROR/)).to be_empty

      # The small image is still cached: shown without downloading it.
      expect(show(s, small)).to eq(["/api/display"])
      # The big one wasn't: downloaded again.
      expect(show(s, big)).to eq(["/api/display", big_path])
    end
  end
end
