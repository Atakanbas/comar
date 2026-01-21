#!/bin/bash
# Arduino Encoder I2C Module - Build and Test Script

set -e

echo "=========================================="
echo "Arduino Encoder I2C Module - Build Script"
echo "=========================================="
echo ""

# Clean build
echo "Step 1: Cleaning old build..."
make clean || true

# Build
echo ""
echo "Step 2: Building firmware..."
make px4_fmu-v6x_default 2>&1 | tee build.log

# Check if module was built
echo ""
echo "Step 3: Checking if module was built..."
if grep -q "arduino_enc_i2c" build.log; then
    echo "✓ Module found in build log"
else
    echo "✗ Module NOT found in build log"
    echo "  Check build.log for errors"
    exit 1
fi

# Check if module is in binary
echo ""
echo "Step 4: Checking if module is in binary..."
if strings build/px4_fmu-v6x_default/px4 2>/dev/null | grep -q "arduino_enc_i2c"; then
    echo "✓ Module found in binary"
else
    echo "✗ Module NOT found in binary"
    echo "  Module may not be linked correctly"
    exit 1
fi

# Check config
echo ""
echo "Step 5: Checking Kconfig..."
if grep -q "CONFIG_MODULES_ARDUINO_ENC_I2C=y" build/px4_fmu-v6x_default/.config 2>/dev/null; then
    echo "✓ Module enabled in config"
else
    echo "✗ Module NOT enabled in config"
    echo "  Check boards/px4/fmu-v6x/default.px4board"
    exit 1
fi

echo ""
echo "=========================================="
echo "Build successful! Ready to flash."
echo "=========================================="
echo ""
echo "Next steps:"
echo "  1. Flash: make px4_fmu-v6x_default upload"
echo "  2. Test: arduino_enc_i2c start -b 4 -a 0x10 -p 50 -f 100000"
echo "  3. Status: arduino_enc_i2c status"
echo "  4. Listen: listener arduino_encoder"
echo ""






