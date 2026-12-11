# frozen_string_literal: true

require "tmpdir"

# The TRMNL Frame (`trmnl_frame`): an ESP32-C5 driving a 31.5" 2560x1440 Spectra 6 panel through
# eight E2803 controllers, whose chip selects, reset and supply are on two TCA9555 I/O expanders,
# with an IST9201 PMIC for the panel's high voltages (lib/frame). Color images get the panel's
# built-in refresh (~19 s); 1-bit images and the message screens a 4 s waveform the firmware loads
# itself (uc3SecLUT in lib/frame/src/epd.cpp), which only knows black and white. Like the other
# color panels, it skips the loading screen on a reset or button wake (showWakeLogo,
# src/status_screens.cpp).
# PNGs are decoded straight into the 4-bit framebuffer (png_draw_6clr, src/png_render.cpp),
# except portrait ones, which go through drawPixel.

RSpec.describe "TRMNL Frame", env: "trmnl_frame" do
  profile = Devices.fetch("trmnl_frame")
  let(:frame) { profile }
  let(:images) { TrmnlSim::Images }

  byod_board name: profile.name, model: profile.model, size: profile.size, battery_v: profile.battery_v,
             inks: profile.inks

  # An 800x480 test picture stretched over the panel.
  def stretched(color) = ->(x, y) { color.(x * 800 / frame.width, y * 480 / frame.height) }

  # How long the panel's next refresh takes: from the firmware's DRF to its POF, in virtual
  # seconds.
  def refresh_seconds(s)
    drf = s.wait(console: /Write DRF/, timeout: 90)["status"]["sim_time_s"]
    s.wait(console: /Write POF/, timeout: 90)["status"]["sim_time_s"] - drf
  end

  it "shows the six inks with the panel's color refresh", :smoke do
    expected = dev.mock.set_spectra6_png("bars", stretched(images.spectra_bars), *frame.size)
    dev.mock.display = { image: "bars", refresh_rate: 300 }
    dev.boot_asleep do |s|
      wait_until_asleep(s)
      dev.mock.next_request("/images/bars.png", timeout: 60) { s.wake }
      expect(refresh_seconds(s)).to be_within(1).of(19)
      wait_until_asleep(s, timeout: 120)
      expect(s).to show_image(expected, tolerance: 16, max_ratio: 0)
    end
  end

  it "shows a 1-bit image with the fast black and white refresh", :smoke do
    w, h = frame.size
    checker = images.checkerboard(64)
    # stripes over a checkerboard, so a misplaced row or half shows
    level = lambda { |x, y|
      if y < h / 2 ? (x / 160).even? : checker.(x, y)
        0
      else
        1
      end
    }
    expected = dev.mock.set_png("bw", level, width: w, height: h, bits: 1)
    dev.mock.display = { image: "bw", refresh_rate: 300 }
    dev.boot_asleep do |s|
      wait_until_asleep(s)
      dev.mock.next_request("/images/bw.png", timeout: 60) { s.wake }
      expect(refresh_seconds(s)).to be_within(0.5).of(4)
      wait_until_asleep(s, timeout: 120)
      expect(s).to show_image(expected, tolerance: 16, max_ratio: 0)
    end
  end

  it "draws a smaller image in the top left corner, on white" do
    w, h = frame.size
    expected = dev.mock.set_spectra6_png("small", images.spectra_bars, 800, 480)
    dev.mock.display = { image: "small", refresh_rate: 300 }
    white = TrmnlSim::Images::SPECTRA6_RGB[:white]
    dev.boot_asleep do |s|
      wait_until_asleep(s)
      refresh(s, "/images/small.png")
      expect(s).to show_image(expected, region: [0, 0, 800, 480], tolerance: 16, max_ratio: 0)
      [[800, 0, w - 800, h], [0, 480, 800, h - 480]].each do |x, y, rw, rh|
        blank = images.expected_spectra6(->(_x, _y) { white }, rw, rh)
        expect(s).to show_image(blank, region: [x, y, rw, rh], tolerance: 16, max_ratio: 0)
      end
    end
  end

  it "turns a portrait image to the panel" do
    w, h = frame.size
    # 1440x2560: the test picture stretched over it
    tall = ->(x, y) { images.spectra_bars.(x * 800 / h, y * 480 / w) }
    dev.mock.set_spectra6_png("tall", tall, h, w)
    dev.mock.display = { image: "tall", refresh_rate: 300 }
    # turned clockwise: the image's top row is the panel's right column (png_draw_6clr draws
    # its (x, y) at (width - 1 - y, x))
    expected = images.expected_spectra6(->(x, y) { tall.(y, w - 1 - x) }, w, h)
    dev.boot_asleep do |s|
      wait_until_asleep(s)
      refresh(s, "/images/tall.png")
      expect(s).to show_image(expected, tolerance: 16, max_ratio: 0)
    end
  end

  # A timer wake only retries quietly; a power-on shows the error right away.
  it "shows an error screen with the fast black and white refresh", :smoke do
    dev.mock.set_fault("/api/display", close: true)
    dev.boot do |s|
      # "can't connect to the API" (no loading screen before it: refresh_cycle_spec checks that)
      expect(refresh_seconds(s)).to be_within(0.5).of(4)
      wait_until_asleep(s, timeout: 120)
      # in black and white only (as luma: the other inks are in between)
      expect(Screen.gray_rows(s.screenshot).flatten.uniq.sort).to eq([0, 255])
    end
  end

  # lib/frame: off until frameInit (after the button is read, src/wake_init.cpp), green once the
  # expanders are powered, blue once the panel and gauge are set up, white while the panel
  # refreshes (epdDisplay), then off; off in deep sleep too (the expanders that sink the LED's
  # cathodes are unpowered).
  it "shows what it is doing on its LED" do
    led = ->(st) { st["led"] }
    dev.boot_asleep do |s|
      expect(led.(wait_until_asleep(s))).to eq("#000000")
      s.wake
      expect(led.(s.wait(console: /EN-SWITCH/, timeout: 30)["status"])).to eq("#00ff00")
      expect(led.(s.wait(console: /Display init/, timeout: 30)["status"])).to eq("#0000ff")
      expect(led.(s.wait(console: /Write DRF/, timeout: 90)["status"])).to eq("#ffffff")
      expect(led.(s.wait(console: /Frame update complete/, timeout: 90)["status"])).to eq("#000000")
      expect(led.(wait_until_asleep(s, timeout: 120))).to eq("#000000")
    end
  end

  it "wakes on a button press" do
    dev.boot_asleep do |s|
      wait_until_asleep(s)
      req = dev.mock.next_request("/api/display", timeout: 60) { s.press(150) }
      expect(req).to have_header("Update-Source", "button")
      wait_until_asleep(s, timeout: 120)
    end
  end

  it "wakes from deep sleep on its other two buttons" do
    dev.boot_asleep do |s|
      %w[BTN3 BTN4].each do |name|
        wait_until_asleep(s)
        boots = s.status["boot_count"]
        s.button(true, name:)
        woken = s.wait(min_boots: boots + 1, timeout: 30)["status"]
        s.button(false, name:)
        expect(woken["boot_count"]).to eq(boots + 1)
        # and sleeps again (the wake reads GPIO0, the main button, after frameInit)
        wait_until_asleep(s, timeout: 120)
      end
    end
  end

  it "keeps the color image in a save point" do
    bars = dev.mock.set_spectra6_png("bars", stretched(images.spectra_bars), *frame.size)
    dev.mock.display = { image: "bars", refresh_rate: 300 }
    Dir.mktmpdir do |tmp|
      path = File.join(tmp, "frame.trmnlsave")
      dev.boot_asleep do |s|
        refresh(s, "/images/bars.png")
        s.save_point(path)
      end
      green = ->(_x, _y) { TrmnlSim::Images::SPECTRA6_RGB[:green] }
      dev.mock.set_spectra6_png("green", green, *frame.size)
      dev.mock.display = { image: "green", refresh_rate: 300 }
      dev.restore(path) do |s|
        wait_until_asleep(s)
        expect(s.status["board"]["name"]).to eq(frame.name)
        expect(s).to show_image(bars, tolerance: 0, max_ratio: 0)
        refresh(s, "/images/green.png")
        expect(s).to show_image(images.expected_spectra6(green, *frame.size), tolerance: 0, max_ratio: 0)
      end
    end
  end
end
