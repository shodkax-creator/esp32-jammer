param([string]$Toolchain='C:\Program Files\AMD\ROCm\bin')
$ErrorActionPreference='Stop'
Push-Location $PSScriptRoot
try {
    $stub='test_out'
    New-Item -ItemType Directory -Force "$stub/driver","$stub/freertos" | Out-Null
    foreach($h in 'M5Unified.h','driver/gpio.h','esp_cpu.h','esp_heap_caps.h','esp_timer.h','freertos/FreeRTOS.h','freertos/task.h','errno.h','cstring'){
        Set-Content -Path "$stub/$h" -Value '' -Encoding ascii
    }
    foreach($name in 'host','smoke'){
        & "$Toolchain/clang++.exe" -ffreestanding -O3 -std=c++17 -Wall -Wextra -Werror -fno-stack-protector "-I$stub" -DCONFIG_IDF_TARGET_ESP32S3=1 -I../upstream/esp-sdr/main/common -I../upstream/nomodem/components/common/esp_sdr/include -c "$name.cpp" -o "$stub/$name.obj"
        if($LASTEXITCODE){throw 'Compile error'}
        & "$Toolchain/lld-link.exe" /dll /noentry /nodefaultlib "/out:$stub/$name.dll" "$stub/$name.obj"
        if($LASTEXITCODE){throw 'Link error'}
    }
    python -c "import ctypes; r=ctypes.CDLL('./test_out/smoke.dll').smoke(); assert r==0, ('smoke.cpp',r); print('RAM-only white noise: 4 x 100 frames, no radio/speaker I/O. UI, G0 toggle, 4 profiles and error handling OK.')"
    if($LASTEXITCODE){throw 'State machine test failed'}
    python test_modem.py
    if($LASTEXITCODE){throw 'DSP test failed'}
}finally{Pop-Location}
