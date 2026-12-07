#include "OboeCallback.h"
#include "types.h"
#include "Platform.h"
#include "SPU.h"

using namespace melonDS;

#define INTERNAL_FRAME_RATE 59.8260982880808f
#define MAX_PULL_FRAMES 8192
#define MAX_PULL_RATIO 8
#define NORMAL_SPEED_MAX_LATENCY_FRAMES 9600 // 200ms @ 48kHz

OboeCallback::OboeCallback(int volume, void (*onErrorCallback)(void), std::ostream* recordingStream) : _volume(volume), onErrorCallback(onErrorCallback), _recordingStream(recordingStream) {
    audioSampleFrac = 0;
    pullBuffer.resize(MAX_PULL_FRAMES * 2);
}

oboe::DataCallbackResult
OboeCallback::onAudioReady(oboe::AudioStream *stream, void *audioData, int32_t numFrames) {
    auto currentInstance = activeInstance.lock();

    if (!currentInstance)
    {
        memset(audioData, 0, numFrames * sizeof(u16) * 2);
        return oboe::DataCallbackResult::Continue;
    }

    int len = numFrames;

    double skew = std::clamp(60.0 / INTERNAL_FRAME_RATE, 0.995, 1.005);
    currentInstance->setAudioOutputSkew(skew);

    int num_in;
    int len_in;
    int mode = fastForwardAudioMode.load(std::memory_order_relaxed);
    if (mode != 0)
    {
        if (mode != activeMode)
        {
            stretcher.reset();
            stretcher.setMaxLatency(NORMAL_SPEED_MAX_LATENCY_FRAMES);
            stretcher.setRatio(1.0);
            activeMode = mode;
        }

        // Pull everything the emulator has produced (up to a limit) and play it back at normal speed
        int maxPull = std::min<int>(MAX_PULL_FRAMES, numFrames * MAX_PULL_RATIO);
        int pulled = currentInstance->readAudioOutput(pullBuffer.data(), maxPull);
        if (pulled > 0)
            stretcher.pushInput(pullBuffer.data(), pulled);

        // Play at normal speed. Whatever can't be played in time is skipped by the stretcher
        stretcher.pullOutput((s16*) audioData, numFrames);
        num_in = numFrames;
        len_in = numFrames;
    }
    else
    {
        activeMode = 0;

        len_in = getNumSamplesOut(len);
        if (len_in > numFrames) len_in = numFrames;

        num_in = currentInstance->readAudioOutput((s16*) audioData, len_in);
    }

    if (num_in < 1)
    {
        memset(audioData, 0, len * sizeof(s16) * 2);
        return oboe::DataCallbackResult::Continue;
    }

    if (_volume < 256)
    {
        s16* samples = (s16*) audioData;
        for (int i = 0; i < num_in * 2; i++)
            samples[i] = ((s32) samples[i] * _volume) >> 8;
    }

    if (num_in < len_in)
    {
        int last = num_in - 1;

        for (int i = num_in; i < len_in; i++)
            ((u32*)audioData)[i] = ((u32*)audioData)[last];
    }

    if (_recordingStream) [[unlikely]]
        _recordingStream->write((char*) audioData, numFrames * sizeof(s16) * 2);

    return oboe::DataCallbackResult::Continue;
}

void OboeCallback::onErrorAfterClose(oboe::AudioStream* stream, oboe::Result result)
{
    if (result == oboe::Result::ErrorDisconnected && onErrorCallback != nullptr) {
        onErrorCallback();
    }
}

int OboeCallback::getNumSamplesOut(int len)
{
    // TODO: adjust to game speed
    float f_len_in = len /* * (curFPS/60.0)*/;
    f_len_in += audioSampleFrac;
    int len_in = (int) floor(f_len_in);
    audioSampleFrac = f_len_in - len_in;

    return len_in;
}