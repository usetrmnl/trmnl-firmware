## What this changes

<!-- One or two sentences: what the device does differently after this PR, and why. Link the issue if there is one (Fixes #123). -->

-

## Devices affected

<!-- Check every model whose behavior changes. Shared code (src/, lib/) usually affects all of them. -->

- [ ] TRMNL OG (`trmnl`, `trmnl_4clr`)
- [ ] TRMNL X (`TRMNL_X` and variants)
- [ ] TRMNL gen2 (`trmnl_gen2`, `trmnl_gen2_4clr`)
- [ ] BYOD / DIY boards: <!-- list envs -->
- [ ] None (CI, scripts, specs or docs only)

## Server or API impact

<!-- New, changed or removed request headers, /api/setup, /api/display or /api/log fields, or anything core or BYOS servers need to handle. Write "None" if nothing changes. -->

None

## How it was tested

<!-- Say what you actually ran. Leave unchecked what you didn't, and say why. -->

- [ ] `pio test -e native` passes
- [ ] Built: <!-- envs, e.g. trmnl, TRMNL_X -->
- [ ] Integration specs (`spec/`): <!-- spec files or "rake check" -->
- [ ] Flashed and run on hardware: <!-- model, panel, what you watched for -->
- [ ] Not tested on hardware

## Checklist

- [ ] Ran `scripts/format.sh`
- [ ] Captive portal HTML changed → ran `convert.py` to regenerate `WifiCaptivePage.h`
- [ ] Power-path changes (sleep, Wi-Fi, display) checked for battery-life impact
- [ ] Screenshots or serial logs attached for visible or behavioral changes

## Notes for reviewers

<!-- Risky areas, follow-ups, things deliberately left out. Delete if empty. -->
