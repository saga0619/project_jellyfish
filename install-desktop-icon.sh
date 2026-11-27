#!/bin/bash
# Desktop Icon Installer for Jellyfish Control

set -e

echo "=========================================="
echo "Jellyfish Desktop Icon Installer"
echo "=========================================="
echo ""

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
DESKTOP_FILE="$SCRIPT_DIR/jellyfish-gui.desktop"
ICON_FILE="$SCRIPT_DIR/jellyfish-icon.png"

# 아이콘이 없으면 간단한 텍스트 아이콘 생성 (ImageMagick 사용)
if [ ! -f "$ICON_FILE" ]; then
    echo "Creating default icon..."
    if command -v convert &> /dev/null; then
        # ImageMagick으로 간단한 아이콘 생성
        convert -size 256x256 xc:lightblue \
                -font DejaVu-Sans-Bold -pointsize 72 \
                -fill darkblue -gravity center \
                -annotate +0+0 "JF" \
                "$ICON_FILE" 2>/dev/null || true
        echo "✓ Icon created"
    else
        echo "⚠ ImageMagick not found, using text icon"
        # 아이콘 없이 진행
        sed -i 's|Icon=.*|Icon=applications-science|' "$DESKTOP_FILE"
    fi
fi

# Desktop 파일에 실행 권한 부여
chmod +x "$DESKTOP_FILE"
echo "✓ Made .desktop file executable"

# 데스크탑에 복사
DESKTOP_DIR="$HOME/Desktop"
if [ ! -d "$DESKTOP_DIR" ]; then
    DESKTOP_DIR="$HOME/바탕화면"
fi

if [ -d "$DESKTOP_DIR" ]; then
    cp "$DESKTOP_FILE" "$DESKTOP_DIR/"
    chmod +x "$DESKTOP_DIR/jellyfish-gui.desktop"
    
    # GNOME에서 실행 권한 신뢰 설정
    if command -v gio &> /dev/null; then
        gio set "$DESKTOP_DIR/jellyfish-gui.desktop" "metadata::trusted" true 2>/dev/null || true
    fi
    
    echo "✓ Icon copied to Desktop: $DESKTOP_DIR"
else
    echo "⚠ Desktop directory not found"
fi

# 시스템 애플리케이션 메뉴에도 추가
LOCAL_APPS="$HOME/.local/share/applications"
mkdir -p "$LOCAL_APPS"
cp "$DESKTOP_FILE" "$LOCAL_APPS/"
echo "✓ Added to application menu"

# 데이터베이스 업데이트
if command -v update-desktop-database &> /dev/null; then
    update-desktop-database "$LOCAL_APPS" 2>/dev/null || true
fi

echo ""
echo "=========================================="
echo "Installation Complete!"
echo "=========================================="
echo ""
echo "You can now:"
echo "  1. Double-click the icon on your Desktop"
echo "  2. Find 'Jellyfish Control GUI' in your application menu"
echo ""
echo "To remove the desktop icon:"
echo "  rm ~/Desktop/jellyfish-gui.desktop"
echo "  rm ~/.local/share/applications/jellyfish-gui.desktop"
echo ""
