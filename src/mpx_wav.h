#pragma once
#include <utils/wav.h>
#include <algorithm>
#include <fstream>
#include <string>
#include <vector>
#include <stdint.h>
#include <string.h>
#include <math.h>

// Mono WAV writer for the MPX recordings. Unlike SDR++'s wav::Writer, which only writes the chunk sizes when
// the file is closed, it rewrites the header every MPX_WAV_HEADER_INTERVAL samples, so a recording stays
// readable (up to the last update) if SDR++ crashes or is killed while recording.
#define MPX_WAV_HEADER_INTERVAL (192000 * 10)

class MPXWavWriter {
public:
    MPXWavWriter(uint32_t samplerate) : _samplerate(samplerate) {}
    ~MPXWavWriter() { close(); }

    // Only takes effect for the next open()
    void setSampleType(wav::SampleType type) {
        _type = (type == wav::SAMP_TYPE_INT32 || type == wav::SAMP_TYPE_FLOAT32) ? type : wav::SAMP_TYPE_INT16;
    }

    bool open(const std::string& path) {
        close();
        file.open(path, std::ios::binary | std::ios::out | std::ios::trunc);
        if (!file.is_open()) { return false; }
        samplesWritten = 0;
        samplesAtHeader = 0;
        writeHeader();
        return file.good();
    }

    bool isOpen() { return file.is_open(); }

    void close() {
        if (!file.is_open()) { return; }
        updateHeader();
        file.close();
    }

    void write(const float* samples, int count) {
        if (!file.is_open() || count <= 0) { return; }
        if (_type == wav::SAMP_TYPE_FLOAT32) {
            file.write((const char*)samples, (std::streamsize)count * sizeof(float));
        }
        else if (_type == wav::SAMP_TYPE_INT32) {
            buf32.resize(count);
            for (int i = 0; i < count; i++) {
                double v = std::clamp<double>(samples[i], -1.0, 1.0) * 2147483647.0;
                buf32[i] = (int32_t)lrint(v);
            }
            file.write((const char*)buf32.data(), (std::streamsize)count * sizeof(int32_t));
        }
        else {
            buf16.resize(count);
            for (int i = 0; i < count; i++) {
                buf16[i] = (int16_t)lrintf(std::clamp<float>(samples[i], -1.0f, 1.0f) * 32767.0f);
            }
            file.write((const char*)buf16.data(), (std::streamsize)count * sizeof(int16_t));
        }
        samplesWritten += count;
        if (samplesWritten - samplesAtHeader >= MPX_WAV_HEADER_INTERVAL) { updateHeader(); }
    }

    uint64_t getSamplesWritten() { return samplesWritten; }

private:
    int bytesPerSample() { return (_type == wav::SAMP_TYPE_INT16) ? 2 : 4; }

    static void put16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
    static void put32(uint8_t* p, uint32_t v) { for (int i = 0; i < 4; i++) { p[i] = (v >> (8 * i)) & 0xFF; } }

    // 44 byte canonical header: RIFF, "fmt " (16 bytes, PCM or IEEE float), "data"
    void writeHeader() {
        uint8_t h[44];
        uint32_t dataBytes = (uint32_t)(samplesWritten * bytesPerSample());
        memcpy(h, "RIFF", 4);
        put32(h + 4, 36 + dataBytes);
        memcpy(h + 8, "WAVEfmt ", 8);
        put32(h + 16, 16);
        put16(h + 20, (_type == wav::SAMP_TYPE_FLOAT32) ? 3 : 1);
        put16(h + 22, 1);
        put32(h + 24, _samplerate);
        put32(h + 28, _samplerate * bytesPerSample());
        put16(h + 32, bytesPerSample());
        put16(h + 34, bytesPerSample() * 8);
        memcpy(h + 36, "data", 4);
        put32(h + 40, dataBytes);
        file.write((const char*)h, sizeof(h));
    }

    // Rewrite the sizes in place and push everything written so far to the OS
    void updateHeader() {
        std::streampos end = file.tellp();
        file.seekp(0);
        writeHeader();
        file.seekp(end);
        file.flush();
        samplesAtHeader = samplesWritten;
    }

    uint32_t _samplerate;
    wav::SampleType _type = wav::SAMP_TYPE_INT16;
    std::ofstream file;
    uint64_t samplesWritten = 0;
    uint64_t samplesAtHeader = 0;
    std::vector<int16_t> buf16;
    std::vector<int32_t> buf32;
};
