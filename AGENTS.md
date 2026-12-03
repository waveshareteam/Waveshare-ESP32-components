# Waveshare ESP32 components

[简体中文](AGENTS_ZH.md)

## Code review rules

- For a driver or BSP change, trace the affected public API to a caller in a BSP, example, or test app. Check the affected component's `idf_component.yml` targets and dependency constraints against its CMake configuration and the ESP-IDF versions used in CI.
- Check changed pin assignments, bus timings, register values, and initialization sequences against the datasheet, schematic, or official example for the affected chip and hardware revision. When initialization or cleanup changes, follow both the success path and the path after a partial failure. Cite the relevant lines and describe the observable effect.
- Write each finding and the merge recommendation in Chinese and English. Use separate paragraphs labeled `中文：` and `English:`. Give the trigger, impact, evidence, and suggested change in both versions of each finding. Preserve identifiers and evidence links.
- Cite the CI job or test that covers the affected component, target, and ESP-IDF version. State which builds, host tests, and hardware tests actually ran. If you find no reproducible issue, name the paths you checked. For any follow-up test, give the steps and expected result.
