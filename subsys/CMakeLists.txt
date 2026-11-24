# Copyright (C) 2023 Alif Semiconductor - All Rights Reserved.
# Use, distribution and modification of this code is permitted under the
# terms stated in the Alif Semiconductor Software License Agreement
#
# You should have received a copy of the Alif Semiconductor Software
# License Agreement with this file. If not, please write to:
# contact@alifsemi.com, or visit: https://alifsemi.com/license

zephyr_include_directories(.)

add_subdirectory(ieee802154)
add_subdirectory_ifdef(CONFIG_ALIF_BLE_HOST bluetooth)
# The Zephyr host cannot select ALIF_BLE_HOST. Build only the encoder
# and queues, not the ROM-host helpers under bluetooth/.
if(CONFIG_ALIF_BLE_AUDIO_HCI AND NOT CONFIG_ALIF_BLE_HOST)
  add_subdirectory(bluetooth/le_audio)
endif()
add_subdirectory(powermgr)
add_subdirectory(modules)
add_subdirectory(dbuf_display)
add_subdirectory(img_assets)
