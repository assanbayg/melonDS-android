#ifndef MELONDS_AUDIOTIMESTRETCHER_H
#define MELONDS_AUDIOTIMESTRETCHER_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

/**
 * Streaming pitch-preserving time stretcher (WSOLA) for interleaved stereo 16-bit audio.
 *
 * Input is consumed at "ratio" times the rate at which output is produced (ratio >= 1 speeds
 * audio up without raising its pitch). Fixed-size output blocks can be requested regardless
 * of how much input is pushed, so it can be driven directly from an audio callback.
 */
class AudioTimeStretcher {
public:
    static constexpr int WINDOW = 1024;           // Frames per grain (~21ms @ 48kHz)
    static constexpr int HOP = WINDOW / 2;        // Output hop (50% overlap)
    static constexpr int TOLERANCE = 256;         // Search range (+/- frames) for the best grain alignment
    static constexpr int DEFAULT_MAX_LATENCY = WINDOW * 4; // Input backlog above which we skip ahead

    AudioTimeStretcher() : window(WINDOW), ola(WINDOW * 2, 0.f) {
        for (int i = 0; i < WINDOW; i++) {
            window[i] = 0.5f - 0.5f * std::cos(2.0 * M_PI * i / WINDOW);
        }
        reset();
    }

    void reset() {
        inBuf.clear();
        outBuf.clear();
        std::fill(ola.begin(), ola.end(), 0.f);
        inBase = 0;
        nominalPos = 0;
        prevStart = 0;
        hasPrev = false;
    }

    /** Input backlog (in frames) above which the stretcher skips ahead, dropping audio to catch up. */
    void setMaxLatency(int frames) {
        maxLatency = std::max(frames, WINDOW * 2 + TOLERANCE * 2);
    }

    void setRatio(double newRatio) {
        ratio = std::min(std::max(newRatio, 1.0), 16.0);
    }

    void pushInput(const int16_t* samples, int frames) {
        inBuf.reserve(inBuf.size() + frames * 2);
        for (int i = 0; i < frames * 2; i++) {
            inBuf.push_back(samples[i]);
        }
    }

    /**
     * Writes exactly outFrames frames. If there is not enough input, the remainder is silence.
     */
    void pullOutput(int16_t* out, int outFrames) {
        while ((int) (outBuf.size() / 2) < outFrames && processGrain()) {
        }

        int available = (int) (outBuf.size() / 2);
        int toCopy = std::min(available, outFrames);
        for (int i = 0; i < toCopy * 2; i++) {
            float v = outBuf[i];
            out[i] = (int16_t) std::min(std::max(v, -32768.f), 32767.f);
        }
        if (toCopy < outFrames) {
            std::fill(out + toCopy * 2, out + outFrames * 2, (int16_t) 0);
        }
        outBuf.erase(outBuf.begin(), outBuf.begin() + toCopy * 2);
    }

private:
    std::vector<float> window;
    std::vector<float> ola;     // Overlap-add accumulator: WINDOW frames, interleaved
    std::vector<float> inBuf;   // Interleaved input, first frame is absolute index inBase
    std::vector<float> outBuf;  // Interleaved output ready to be consumed
    int64_t inBase = 0;
    double nominalPos = 0;      // Absolute input frame where the next grain nominally starts
    int64_t prevStart = 0;
    bool hasPrev = false;
    double ratio = 1.0;
    int maxLatency = DEFAULT_MAX_LATENCY;

    int64_t inEnd() const { return inBase + (int64_t) (inBuf.size() / 2); }
    float inL(int64_t frame) const { return inBuf[(frame - inBase) * 2]; }
    float inR(int64_t frame) const { return inBuf[(frame - inBase) * 2 + 1]; }

    bool processGrain() {
        // Don't let the input backlog (and thus latency) grow unbounded
        // (the alignment search then lines the new grain up with the previous one)
        if (inEnd() - (int64_t) nominalPos > maxLatency) {
            nominalPos = (double) (inEnd() - WINDOW * 2 - TOLERANCE * 2);
        }

        int64_t nominal = (int64_t) std::llround(nominalPos);
        if (nominal + TOLERANCE + WINDOW > inEnd()) {
            return false;
        }

        int64_t start = nominal;
        if (hasPrev) {
            start = findBestStart(nominal);
        }

        // Overlap-add the windowed grain
        for (int i = 0; i < WINDOW; i++) {
            float w = window[i];
            ola[i * 2] += inL(start + i) * w;
            ola[i * 2 + 1] += inR(start + i) * w;
        }

        // The first half is complete: emit it and shift the accumulator
        outBuf.insert(outBuf.end(), ola.begin(), ola.begin() + HOP * 2);
        std::copy(ola.begin() + HOP * 2, ola.begin() + WINDOW * 2, ola.begin());
        std::fill(ola.begin() + (WINDOW - HOP) * 2, ola.begin() + WINDOW * 2, 0.f);

        prevStart = start;
        hasPrev = true;
        nominalPos += HOP * ratio;

        // Discard input that can no longer be referenced
        int64_t keepFrom = std::min(prevStart + HOP, (int64_t) std::llround(nominalPos) - TOLERANCE);
        if (keepFrom > inBase + 8192) {
            int64_t drop = keepFrom - inBase;
            inBuf.erase(inBuf.begin(), inBuf.begin() + drop * 2);
            inBase += drop;
        }
        return true;
    }

    // Finds the grain start near `nominal` whose beginning best matches the natural continuation
    // of the previously used grain.
    int64_t findBestStart(int64_t nominal) const {
        int64_t refStart = prevStart + HOP;
        int64_t lo = std::max<int64_t>(nominal - TOLERANCE, inBase);
        int64_t hi = nominal + TOLERANCE;

        constexpr int STRIDE = 2;
        double bestScore = -1e30;
        int64_t best = nominal;

        for (int64_t c = lo; c <= hi; c += STRIDE) {
            double dot = 0, energy = 1e-3;
            for (int i = 0; i < HOP; i += STRIDE) {
                float a = inL(refStart + i) + inR(refStart + i);
                float b = inL(c + i) + inR(c + i);
                dot += (double) a * b;
                energy += (double) b * b;
            }
            double score = dot / std::sqrt(energy);
            if (score > bestScore) {
                bestScore = score;
                best = c;
            }
        }
        return best;
    }
};

#endif //MELONDS_AUDIOTIMESTRETCHER_H
