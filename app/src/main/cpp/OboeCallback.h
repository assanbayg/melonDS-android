#ifndef MELONDS_OBOECALLBACK_H
#define MELONDS_OBOECALLBACK_H

#include <oboe/Oboe.h>
#include <atomic>
#include <fstream>
#include <vector>
#include "AudioTimeStretcher.h"
#include "MelonInstance.h"

class OboeCallback : public oboe::AudioStreamCallback {
private:
    int _volume;
    void (*onErrorCallback)(void);
    std::ostream* _recordingStream;
    float audioSampleFrac;
    std::atomic_int fastForwardAudioMode { 0 };
    int activeMode = 0;
    AudioTimeStretcher stretcher;
    std::vector<int16_t> pullBuffer;

public:
    std::weak_ptr<MelonDSAndroid::MelonInstance> activeInstance;

    OboeCallback(int volume, void (*onErrorCallback)(void)) : OboeCallback(volume, onErrorCallback, nullptr) { };
    OboeCallback(int volume, void (*onErrorCallback)(void), std::ostream* recordingStream);
    oboe::DataCallbackResult onAudioReady(oboe::AudioStream *stream, void *audioData, int32_t numFrames) override;
    void onErrorAfterClose(oboe::AudioStream* stream, oboe::Result result) override;

    /**
     * Sets how audio is handled while fast-forwarding:
     * 0 - raw output from the emulator
     * 1 - normal speed (same tempo and pitch). Audio lags behind the game and skips ahead to catch up
     */
    void setFastForwardAudioMode(int mode) { fastForwardAudioMode = mode; }
    
private:
    int getNumSamplesOut(int len);
};


#endif //MELONDS_OBOECALLBACK_H
