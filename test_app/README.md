# Unit test app

On-target Unity tests for the components in this repository. This app runs Unity's interactive test menu (`unity_run_menu()`). It contains no tests of its own: each component's `test/` directory is linked in through `TEST_COMPONENTS`.

Currently covered: `esp32sys` (`Queue`, `Mutex`, `LockGuard`, `BinarySemaphore`, `Task`, `EventDispatcher`) and `esp32twai` (`SelfTest`, `send()`, `TwaiMessage`, `TwaiAcceptFilter`, the accept filter and lifecycle of `Twai`, `TwaiReceiver`) and `esp32ble` (`Host`, `Gap`, `GattServer`, `Peripheral`, with no central) and `esp32gnss` (the `Gnss` driver, with the UART in loopback and no receiver), 147 tests. The sdkconfig turns NimBLE on for `esp32ble`.

## Running the tests

From an ESP-IDF 6.1 terminal (in VS Code, **ESP-IDF: Open ESP-IDF Terminal**; or `source ~/.espressif/tools/activate_idf_v6.1.sh`):

```sh
cd test_app
python run_tests.py --flash          # build, flash, run all tests (ESP32-S3)
python run_tests.py --flash -t esp32 # same, for an original ESP32 board
python run_tests.py                  # run again without reflashing
python run_tests.py "[queue]"        # tests tagged [queue]
python run_tests.py '"Queue preserves FIFO order"'   # one test by name
python run_tests.py -p /dev/cu.usbmodem1201           # explicit port
```

`run_tests.py`:

- finds the board by USB vendor ID: Espressif's native USB first, then common USB-UART bridges (CP210x, CH340/CH343, FTDI);
- with `--flash`, builds and flashes using the CMake preset for `--target` (default `esp32s3`);
- resets it and waits for the Unity prompt;
- sends the filter and streams the output;
- exits with **0** if all tests passed, **1** if any failed, or **2** if the run couldn't complete (no board, no prompt, timeout, build or flash failure, or no tests matched the filter).

The filter goes straight to the Unity menu:

| Filter | Runs |
|---|---|
| `*` (default) | all tests |
| `[tag]` | tests with that tag |
| `![tag]` | tests without that tag |
| `"name"` | the test with that exact name |

To use the menu interactively instead:

```sh
idf.py --preset esp32s3 -p /dev/cu.usbmodem1201 build flash monitor
```

Press Enter for the numbered list, type a filter or number and press Enter to run it, and press Ctrl+] to exit.

The board is left running the test app. Flash your project's own app again when you're done.

## Writing tests for a component

Add a `test/` directory to the component. ESP-IDF builds it as a separate component called `<component>_test`:

```
esp32sys/
└── test/
    ├── CMakeLists.txt
    └── test_queue.cpp
```

```cmake
# test/CMakeLists.txt
idf_component_register(SRCS "test_queue.cpp"
    INCLUDE_DIRS "."
    REQUIRES unity esp32sys
)
```

```cpp
#include "unity.h"

TEST_CASE( "Queue preserves FIFO order", "[esp32sys][queue]" )
{
    // TEST_ASSERT_* ...
}
```

- **Names:** test names must be unique across the app, because `run_tests.py '"name"'` selects by exact name.
- **Tags:** give every test a component tag such as `[esp32sys]` and a feature tag such as `[queue]`, so each can be run on its own.
- **Tests that start tasks:** clean up before returning, for example by having the task call `vTaskDelete( nullptr )`. Don't leave a task using stack variables from a test that has already finished.
- **Adding a new source file** means listing it in `test/CMakeLists.txt` and rebuilding.

## Adding another component

Edit [CMakeLists.txt](CMakeLists.txt):

```cmake
set(EXTRA_COMPONENT_DIRS
    "../esp32sys"
    "../esp32twai"   # new
)

set(TEST_COMPONENTS "esp32sys esp32twai")
```

List component directories individually rather than the repository root (`..`). Any component found gets built, and `esp32ble` fails to build unless NimBLE is turned on in `sdkconfig.defaults`.

## Don't add this repository's root to a project's component paths

ESP-IDF treats any directory containing a `CMakeLists.txt` as a component when it scans a folder. If a project adds this whole repository (for example `EXTRA_COMPONENT_DIRS local_components`), ESP-IDF also tries to use `test_app/` as a component, and the build fails at its `project()` call. Add each component's own directory instead, or use `path:` dependencies in `idf_component.yml`.

## Targets and configuration

Each supported chip is a preset in [CMakePresets.json](CMakePresets.json) with its own build directory, and its own sdkconfig inside it:

| Preset | Board | Build directory and sdkconfig |
|---|---|---|
| `esp32s3` | ESP32-S3, native USB port | `build/esp32s3/` |
| `esp32` | original ESP32, USB-UART bridge | `build/esp32/` |

Settings come from two files:

- [sdkconfig.defaults](sdkconfig.defaults): settings for every target.
- `sdkconfig.defaults.<target>`, for example [sdkconfig.defaults.esp32s3](sdkconfig.defaults.esp32s3): settings for one chip. ESP-IDF applies this on top of `sdkconfig.defaults` automatically for that target.

**Defaults only apply when the sdkconfig is created.** After changing either file, delete that target's sdkconfig and rebuild:

```sh
rm build/esp32s3/sdkconfig && idf.py --preset esp32s3 build
```

These settings aren't in the Espressif template this app came from:

| Setting | File | Why |
|---|---|---|
| `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y` | `sdkconfig.defaults.esp32s3` | The board is connected through the ESP32-S3's native USB port. Unity reads menu commands from the console, and the default secondary USB console is output-only, so USB Serial/JTAG must be the primary console. The original ESP32 has no USB Serial/JTAG, so this can't go in `sdkconfig.defaults`. |
| `CONFIG_UNITY_ENABLE_64BIT=y` | `sdkconfig.defaults` | Needed for `TEST_ASSERT_EQUAL_UINT64` and the other 64-bit assertions. Without it they fail with "Unity 64-bit Support Disabled". |

The template sets the watchdogs off, flash size to 4 MB (fine on the 16 MB module), comprehensive heap poisoning and strong stack checking.

### Adding a target

1. Add a preset to `CMakePresets.json` with `IDF_TARGET` set to the chip, `binaryDir` set to `build/<target>`, and `SDKCONFIG` set to `${sourceDir}/build/<target>/sdkconfig`.
2. Add the target name to `TARGETS` in `run_tests.py`.
3. If the chip needs its own settings, add a `sdkconfig.defaults.<target>` file.

Keep `binaryDir` a relative path. `idf.py` reads it directly and doesn't expand `${sourceDir}`, so `"${sourceDir}/build/..."` creates a folder literally named `${sourceDir}`. `SDKCONFIG` can use `${sourceDir}` because it's passed to CMake, which expands it.

### `IDF_PRESET` and `IDF_TARGET` from the VS Code terminal

When a project configuration is selected, the VS Code extension exports `IDF_PRESET` (for ESP-IDF 6.0 and later) with that configuration's name, and `idf.py` treats it as `--preset`. It also exports `IDF_TARGET` with that configuration's chip, and `idf.py` refuses to build when it differs from the preset's target. Both belong to your project's configuration, not this app's. `run_tests.py` removes both and always passes `--preset` explicitly. When you run `idf.py` here by hand, first `unset IDF_PRESET IDF_TARGET`, and always give `--preset` yourself.

## Why not the VS Code Testing panel?

The ESP-IDF VS Code extension (2.3.0) has a Testing panel for Unity tests, but it doesn't work for this app:

1. **It only knows its own test app.** It expects a `unity-app/` folder at the root of the VS Code workspace, generated from its template, and it fills in `TEST_COMPONENTS` only when it creates that folder. It doesn't know about this one.
2. **It builds the wrong project.** When a project configuration from `CMakePresets.json` is selected, **Unit Test: Build and Flash Unit Test App** builds the workspace's main project instead of the test app. It only takes the build directory from the selected configuration.
3. **Its reset leaves the board in download mode.** When the runner connects, it toggles the port's DTR/RTS lines. On the ESP32-S3's native USB port that reboots the board twice: first into the test app, which prints the prompt the runner waits for, then into download mode ("waiting for download"). The runner then waits forever for test results. `run_tests.py` uses esptool's reset instead.

The runner's reset may work through a USB-UART bridge port with the usual auto-reset circuit (the DevKit's "COM" port) and a UART console. That hasn't been tried.

## Troubleshooting

| Symptom | Cause |
|---|---|
| `Did not see the Unity prompt` | The test app isn't on the board (run with `--flash`), or its console is on a different port. |
| Board prints `waiting for download` | It was reset into download mode, for example by the VS Code runner. Run `run_tests.py` again, or press the board's RESET button. |
| The build output isn't `esp32lib_test_app.bin` | Another project was built into this `build/` folder, for example by the VS Code extension (issue 2 above). Delete `build/`, then use `run_tests.py --flash`. |
| `No preset 'default' found in CMake presets` | You ran `idf.py` by hand in the VS Code ESP-IDF terminal without `--preset`, so it used `IDF_PRESET` from your project. Pass `--preset esp32s3` or `--preset esp32`. |
| `was generated for target 'esp32s3', but environment variable IDF_TARGET is set to 'esp32'` | `IDF_TARGET` from your project's configuration, in the VS Code ESP-IDF terminal. `run_tests.py` ignores it; by hand, `unset IDF_TARGET` first. |
| A folder named `${sourceDir}` appears | A preset's `binaryDir` uses `${sourceDir}`. Make it relative and delete that folder. |
| `No ESP32 board found` | The board's USB-UART chip isn't one the script recognises. Pass `--port`. |
| `pyserial not found` or `idf.py` not found | You're not in an ESP-IDF terminal. Activate ESP-IDF 6.1 first. |
| `No tests matched filter` | Check the tag spelling, or quote the name exactly: `'"name"'`. |
