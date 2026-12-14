#pragma once

#include <thread>

#include "board.h"
#include "board_controller.h"
#include "serial.h"


class FreeEEG : public Board
{

protected:
    volatile bool keep_alive;
    bool initialized;
    bool is_streaming;
    std::thread streaming_thread;
    Serial *serial;
    // dont know exact package size and it can be changed with new firmware versions, its >=
    // min_package_size and we can check start\stop bytes, and it depends on exact board
    int min_package_size;
    // FreeEEG32 only: a frame ends only at a known length (see read_thread), because the
    // 0xC0 0xA0 pair can also occur inside the aux bytes of extended frames
    bool exact_frame_length;

    int open_port ();
    int set_port_settings ();
    void read_thread ();
    bool is_frame_end (int pos, int learned_size, int extended_seen, bool synced) const;

public:
    FreeEEG (int board_id, struct BrainFlowInputParams params);
    ~FreeEEG ();

    int prepare_session ();
    int start_stream (int buffer_size, const char *streamer_params);
    int stop_stream ();
    int release_session ();
    int config_board (std::string config, std::string &response);

    static constexpr int start_byte = 0xA0;
    static constexpr int end_byte = 0xC0;
    // FreeEEG32 frame sizes counted after the 0xA0 header: sequence number, 32 x 24-bit EEG,
    // 6 aux bytes, 0xC0 (105-byte frames), and extended frames with 16 more aux bytes before
    // the 0xC0: PPG red/IR/green, PPG counter, sync pulse counter, ping ID, pulse offset, flags
    // (121-byte frames, firmware before the motion sensor). Current firmware adds 13 more:
    // accel X/Y/Z, gyro X/Y/Z (16-bit each), motion counter (134-byte frames). Firmware 1.0.0
    // adds an info byte before the 0xC0 (135-byte frames): byte (sequence number & 15) of a
    // 16-byte info record with the firmware version and build. Firmware 1.1.0 also puts it in
    // the last aux byte of classic frames (offset 102 after the header; 0 before).
    static constexpr int classic_size = 1 + 32 * 3 + 6 + 1;
    static constexpr int extended_ppg_size = classic_size + 16;
    static constexpr int extended_size = extended_ppg_size + 13;
    static constexpr int info_size = extended_size + 1;
    // Info record: 0 magic 0xF3, 1 frame format version, 2-4 firmware version major, minor,
    // patch, 5-8 build ID (first 4 bytes), 9 features, 10-11 sample rate (Hz), 12-14 reserved,
    // 15 CRC-8 (poly 0x07, init 0) over 0-14. All big-endian.
    static constexpr int info_record_size = 16;
    static constexpr int info_magic = 0xF3;
    static bool is_extended_size (int pos)
    {
        return (pos == extended_ppg_size) || (pos == extended_size) || (pos == info_size);
    }
    // LSM6DSOX at +-4 g and +-500 dps: 0.122 mg and 17.5 mdps per count
    static constexpr double accel_scale = 0.122e-3;
    static constexpr double gyro_scale = 17.5e-3;
    static constexpr double ads_gain = 8.0;
    static constexpr double ads_vref = 2.5;
};
