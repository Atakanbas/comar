#!/bin/bash
# Check build status and build if needed

echo "=========================================="
echo "Arduino Encoder I2C - Build Check"
echo "=========================================="
echo ""

# Check if build directory exists
if [ ! -d "build/px4_fmu-v6x_default" ]; then
    echo "❌ Build directory NOT found"
    echo "   Need to build first!"
    echo ""
    echo "Running: make clean && make px4_fmu-v6x_default"
    echo ""
    make clean
    make px4_fmu-v6x_default
    exit $?
fi

echo "✓ Build directory exists"
echo ""

# Check if binary exists
if [ ! -f "build/px4_fmu-v6x_default/px4" ]; then
    echo "❌ Binary NOT found"
    echo "   Need to build!"
    echo ""
    echo "Running: make px4_fmu-v6x_default"
    echo ""
    make px4_fmu-v6x_default
    exit $?
fi

echo "✓ Binary exists"
echo ""

# Check if module is in config
if grep -q "CONFIG_MODULES_ARDUINO_ENC_I2C=y" build/px4_fmu-v6x_default/.config 2>/dev/null; then
    echo "✓ Module enabled in config"
else
    echo "❌ Module NOT enabled in config"
    echo "   Check boards/px4/fmu-v6x/default.px4board"
    exit 1
fi
echo ""

# Check if module is in binary
MODULE_COUNT=$(strings build/px4_fmu-v6x_default/px4 2>/dev/null | grep -c "arduino_enc_i2c" || echo "0")
if [ "$MODULE_COUNT" -gt 0 ]; then
    echo "✓ Module found in binary ($MODULE_COUNT occurrences)"
else
    echo "❌ Module NOT found in binary"
    echo "   Module may not be linked correctly"
    echo "   Rebuilding..."
    echo ""
    make clean
    make px4_fmu-v6x_default
    exit $?
fi
echo ""

# Check if main function is exported
if nm build/px4_fmu-v6x_default/px4 2>/dev/null | grep -q "arduino_enc_i2c_main"; then
    echo "✓ Main function found in binary"
else
    echo "⚠ Main function NOT found in binary (may be stripped)"
fi
echo ""

echo "=========================================="
echo "Build check complete!"
echo "=========================================="
echo ""
echo "Next step: Flash to Pixhawk"
echo "  make px4_fmu-v6x_default upload"
echo ""






