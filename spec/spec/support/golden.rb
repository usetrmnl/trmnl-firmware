# frozen_string_literal: true

require "fileutils"

# Golden screenshots: golden/<name> for the TRMNL OG (and 800x480 panels that draw like it),
# golden/<env>/<name> for devices with their own. UPDATE_GOLDEN=1 rewrites them from
# the screen instead of comparing; look at every new or rewritten golden before committing it.
module Golden
  DIR = File.join(Builds::HERE, "golden")

  # The golden screenshots of devices other than the TRMNL OG (whose goldens and regions the
  # tests name): golden/<env>/<name>, compared in the region given here ({env => {name =>
  # [x, y, w, h]}}).
  REGIONS = {
    "TRMNL_X" => {
      # all but the "TRMNL firmware <version> (<git hash>)" line
      "setup_screen_body.png" => [0, 64, 1872, 1340],
      "setup_screen_top_right.png" => [640, 0, 1232, 64],
      # 'Connect your phone or computer to:' / '"TRMNL-000001" Wi-Fi'
      "setup_ssid_line.png" => [400, 1236, 1072, 88],
      # "Can't connect to Wi-Fi. Will keep trying." (the X's font has the apostrophe) and how to
      # open Wi-Fi & Settings from the menu
      "wifi_failed_message.png" => [96, 1160, 1680, 96],
      # "Wi-Fi connected, but can't reach the API." and how to retry (Next Screen in the menu)
      "api_unable_to_connect.png" => [528, 304, 816, 136],
      # "API responded, but the image download failed." and how to advance (Next Screen in the menu)
      "image_download_failed.png" => [528, 304, 816, 136],
      # "Wi-Fi connected, but the firmware update download failed." and where Wi-Fi & Settings is
      "firmware_update_error.png" => [256, 360, 1360, 104],
      # "The image format is not supported."
      "format_error.png" => [624, 1184, 624, 64],
      # "Please visit trmnl.com/start" / "with Friendly ID SIMTST to finish setup"
      "friendly_id_message.png" => [560, 1156, 752, 112],
      # "Wi-Fi connected, but can't connect to the API." and the QR code hint
      "wifi_internal_error.png" => [688, 1160, 496, 184],
      # "Wi-Fi connected, but the signal is weak."
      "wifi_weak.png" => [584, 1192, 704, 56],
      # "Image download timed out. Check your network connection."
      "image_timeout.png" => [416, 1192, 1040, 56]
    },
    # the 960x540 FastEPD panels: Inter_18 at the OG's rows (the centred logo runs into them)
    "TRMNL_X_PAPERS3" => { "api_unable_to_connect.png" => [0, 304, 960, 144] },
    "TRMNL_X_LILYGO_T5PRO" => { "api_unable_to_connect.png" => [0, 304, 960, 144] },
    # 400x600: the centred logo runs into the text too
    "m5_paper_color" => { "api_unable_to_connect.png" => [0, 304, 400, 96] }
  }.freeze

  # The Spectra 6 panels' fast mode, which draws the text screens, leaves black a dark gray:
  # (54, 54, 42) in the simulator, after a real E1004. The goldens check the text, not its shade.
  SPECTRA6_TOLERANCE = 64

  # A screen that doesn't match; the message says where the actual screen was saved.
  class Mismatch < StandardError; end

  module_function

  def path(*parts) = File.join(DIR, *parts)

  # The device's own region for golden `name` (nil: it has none).
  def own_region(name, device) = REGIONS.dig(device.env, name)

  # The compare options the device's goldens need.
  def compare_options(device) = device.inks == "spectra6" ? { tolerance: SPECTRA6_TOLERANCE } : {}

  # The golden screenshot `name` for `device`: its own in golden/<env>/ if it has that
  # directory, else the OG's in golden/ for other 800x480 panels (same layout), else
  # golden/<env>/name (missing: see `check`).
  def for_device(name, device)
    return path(name) if device.env == "trmnl"

    own = path(device.env, name)
    File.directory?(File.dirname(own)) || device.size != [800, 480] ? own : path(name)
  end

  # Compare the screen of `sim` (or its `region`) to the PNG at `file`. With `write_missing`,
  # a missing golden is written from the screen instead; with `update` (UPDATE_GOLDEN)
  # every golden is. Raises Mismatch, saving the actual screen next to the golden as
  # `<name>.<actual_suffix>.png`.
  def check(sim, file, region: nil, actual_suffix: "actual", write_missing: false, update: Builds::UPDATE_GOLDEN,
            **compare)
    if update || (write_missing && !File.exist?(file))
      sim.screenshot(file, region:)
      return
    end
    unless File.exist?(file)
      raise Mismatch,
            "no golden #{file}: make it with UPDATE_GOLDEN=1 and check it before committing it"
    end

    result = sim.compare_screen(file, region:, **compare)
    return if result["match"]

    actual = file.sub(/\.png\z/, ".#{actual_suffix}.png")
    sim.screenshot(actual, region:)
    raise Mismatch, format("screen differs from %<file>s: %<px>d px (%<ratio>.4f%%); actual saved to %<actual>s",
                           file:, px: result["diff_pixels"], ratio: result["diff_ratio"] * 100, actual:)
  end

  # Golden::check against `for_device(name)`, in the device's own region for it if it has one.
  # A missing golden fails instead of being written unless UPDATE_GOLDEN=1: a new
  # device's goldens are made on purpose, and looked at before they are committed. Only the
  # device's own goldens are rewritten (another device's run leaves the OG's alone).
  def check_device(sim, name, device, region: nil, **compare)
    file = for_device(name, device)
    update = Builds::UPDATE_GOLDEN && (device.env == "trmnl" || File.basename(File.dirname(file)) == device.env)
    compare = { **compare_options(device), **compare }
    check(sim, file, region: own_region(name, device) || region, actual_suffix: "#{device.env}.actual", update:,
                     **compare)
  end

  # Centred message text (an error, the QA results...), given the OG's golden `name` and its
  # `region`: the device's own golden if REGIONS has one, else, on panels drawing in the OG's
  # font at the OG's rows (Device#og_font?), the OG's golden moved to stay centred on the panel.
  def check_text(sim, name, region, device, **compare)
    compare = { **compare_options(device), **compare }
    if (own = own_region(name, device))
      check(sim, path(device.env, name), region: own, write_missing: true, **compare)
    elsif device.og_font?
      x, y, w, h = region
      check(sim, path(name), region: [x + ((device.width - 800) / 2), y, w, h], write_missing: true, **compare)
    else
      raise Mismatch,
            "no #{name} golden for #{device.name}: add golden/#{device.env}/#{name} and its Golden::REGIONS entry"
    end
  end
end
