.SUFFIXES:

ifeq ($(strip $(DEVKITARM)),)
$(error "Please set DEVKITARM in your environment. export DEVKITARM=<path to>devkitARM")
endif

TOPDIR ?= $(CURDIR)
include $(DEVKITARM)/3ds_rules

CTRULIB         ?= $(DEVKITPRO)/libctru
TARGET          := irbeam
SOURCES         := source
APP_TITLE       := IR Beam
APP_DESCRIPTION := Record and send infrared
APP_AUTHOR      := you
APP_ICON        := $(CTRULIB)/default_icon.png

ARCH    := -march=armv6k -mtune=mpcore -mfloat-abi=hard -mtp=soft
CFLAGS  := -g -Wall -O2 -mword-relocations -ffunction-sections $(ARCH) \
           -I$(CTRULIB)/include -D__3DS__
LDFLAGS := -specs=3dsx.specs -g $(ARCH) -Wl,-Map,$(TARGET).map -L$(CTRULIB)/lib
LIBS    := -lctru -lm

OBJS := $(patsubst $(SOURCES)/%.c,build/%.o,$(wildcard $(SOURCES)/*.c))

_3DSXFLAGS += --smdh=$(TARGET).smdh

.PHONY: all cia clean
all: $(TARGET).3dsx

# CIA: needs makerom and bannertool on PATH (the GitHub workflow builds them)
cia: $(TARGET).cia

$(TARGET).bnr: cia/banner.png cia/audio.wav
	bannertool makebanner -i cia/banner.png -a cia/audio.wav -o $@

$(TARGET).icn: cia/icon.png Makefile
	bannertool makesmdh -s "$(APP_TITLE)" -l "$(APP_DESCRIPTION)" -p "$(APP_AUTHOR)" -i cia/icon.png -o $@

$(TARGET).cia: $(TARGET).elf $(TARGET).bnr $(TARGET).icn cia/app.rsf
	makerom -f cia -o $@ -elf $(TARGET).elf -rsf cia/app.rsf -target t -exefslogo -banner $(TARGET).bnr -icon $(TARGET).icn

$(TARGET).3dsx: $(TARGET).elf $(TARGET).smdh

$(TARGET).elf: $(OBJS)
	$(CC) $(LDFLAGS) $(OBJS) $(LIBS) -o $@

$(TARGET).smdh: Makefile
	smdhtool --create "$(APP_TITLE)" "$(APP_DESCRIPTION)" "$(APP_AUTHOR)" $(APP_ICON) $@

build/%.o: $(SOURCES)/%.c | build
	$(CC) -MMD -MP -MF build/$*.d $(CFLAGS) -c $< -o $@

build:
	mkdir -p build

clean:
	rm -rf build $(TARGET).elf $(TARGET).3dsx $(TARGET).smdh $(TARGET).map $(TARGET).bnr $(TARGET).icn $(TARGET).cia

-include $(wildcard build/*.d)
