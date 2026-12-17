..
   Copyright (c) Analog Devices, Inc. All Rights Reserved.

.. _bluetooth-zephyr-pbp-broadcast:

Zephyr host public broadcast
############################

Overview
********

Public broadcast source and sink on Zephyr's Bluetooth host. ISO audio
goes over HCI. This is not the ROM host used by the samples under
``samples/bluetooth/le_audio``.

The image starts as a source. The Zephyr shell switches the role:

.. code-block:: console

   uart:~$ pbp sink
   uart:~$ pbp source
   uart:~$ pbp status
   uart:~$ pbp name
   uart:~$ pbp name PBP-a1b2

The console prints ``Mode: source`` or ``Mode: sink`` when the role is
reached. SW0 toggles between the two. The source takes the codec line
input. The sink scans for the broadcast name and plays it on the codec.

``CONFIG_ZEPHYR_PBP_STATS`` adds ISO counters to ``pbp status``: send
attempts, successful sends, send errors, empty-queue retries, and
received SDUs. It is off unless selected.

``CONFIG_ALIF_BLE_AUDIO_PRESENTATION_TIMING`` is off by default. The
MCLK presentation compensation in the audio datapath is not called
either. Presentation delay is the same QoS field on a connected stream
and on a broadcast stream. When the option is selected, this sample
inserts or drops I2S samples so the rate follows the controller
timestamps. It does not call ``gapi_isooshm_dp_get_local_time()``.
That call bus-faults on the HCI image, because the shared-memory clock
is started only with the ROM host. The correction does not hold a fixed
presentation delay. With the stats option also selected, ``pbp status``
prints the last correction.

``pbp name`` prints the broadcast name. ``pbp name <name>`` sets it.
The Kconfig string is the default. ``pbp source`` advertises the name
in use, including when the board is already a source. The sink scans
for the name in use when it starts.

``automation/pytest/tests/pbp_broadcast.py`` sets one name on both
boards, then switches the second board to the sink. CI flashes this
image to both boards and runs that test. The console ports come from
``pytest.ini``, which CI fills from ``HEDUT1`` and ``HEDUT2``.

The default broadcast name and program info are ``Alif PBP``. The
device name is ``Alif PBP``. Sampling rate, frame duration, octets per
frame, retransmissions, transport latency, presentation delay, and
channel count come from the audio datapath. One BIS is started per
channel. The datapath defaults are 48 kHz, 10 ms, 100 octets, and two
channels.

Requirements
************

* Alif Balletto Development Kit, RTSS-HE

Building and Running
********************

This sample can be found under
:zephyr_file:`samples/bluetooth/zephyr/pbp_broadcast` in the
sdk-alif tree.

.. code-block:: console

   west build -b alif_b1_dk/ab1c1f4m51820ph0/rtss_he \
     samples/bluetooth/zephyr/pbp_broadcast
