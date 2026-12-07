#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_dsp/juce_dsp.h>
#include <array>
#include <atomic>
#include <cmath>
#include <vector>

struct VisualizerState
{
    static constexpr int fftOrder = 10;
    static constexpr int fftSize  = 1 << fftOrder;
    static constexpr int scopePoints = 128;

    std::atomic<float> inLevelL  { 0.0f }, inLevelR  { 0.0f };
    std::atomic<float> outLevelL { 0.0f }, outLevelR { 0.0f };
    std::atomic<float> autoGainDb { 0.0f };

    std::array<float, fftSize> fftBuffer {};
    std::atomic<int> fftIndex { 0 };
    std::atomic<bool> fftReady { false };

    std::array<float, scopePoints> scopeL {};
    std::array<float, scopePoints> scopeR {};
    std::atomic<int> scopeIndex { 0 };

    void pushSamples (const float* left, const float* right, int numSamples) noexcept
    {
        float peakInL = 0.0f, peakInR = 0.0f;
        int idx = fftIndex.load (std::memory_order_relaxed);
        int sIdx = scopeIndex.load (std::memory_order_relaxed);

        for (int i = 0; i < numSamples; ++i)
        {
            const float l = left[i];
            const float r = right[i];
            peakInL = std::max (peakInL, std::abs (l));
            peakInR = std::max (peakInR, std::abs (r));

            if (! fftReady.load (std::memory_order_acquire))
            {
                fftBuffer[(size_t) idx++] = 0.5f * (l + r);
                if (idx >= fftSize)
                {
                    idx = 0;
                    fftReady.store (true, std::memory_order_release);
                }
            }

            if ((i & 3) == 0)
            {
                scopeL[(size_t) sIdx] = l;
                scopeR[(size_t) sIdx] = r;
                sIdx = (sIdx + 1) % scopePoints;
            }
        }

        fftIndex.store (idx, std::memory_order_relaxed);
        scopeIndex.store (sIdx, std::memory_order_relaxed);
        outLevelL.store (peakInL, std::memory_order_relaxed);
        outLevelR.store (peakInR, std::memory_order_relaxed);
    }
};

class MbudSpaceProcessor : public juce::AudioProcessor
{
public:
    MbudSpaceProcessor()
        : AudioProcessor (BusesProperties()
              .withInput  ("Input",  juce::AudioChannelSet::stereo(), true)
              .withOutput ("Output", juce::AudioChannelSet::stereo(), true)),
          params (*this, nullptr, "PARAMS", createLayout())
    {
    }

    void prepareToPlay (double sampleRate, int samplesPerBlock) override
    {
        sr = sampleRate;
        maxBlock = juce::jmax (1, samplesPerBlock);
        juce::dsp::ProcessSpec spec { sr, (juce::uint32) maxBlock, 2 };

        oversampling.reset();
        oversampling.initProcessing ((size_t) maxBlock);
        const float latency = oversampling.getLatencyInSamples();
        setLatencySamples (juce::roundToInt (latency));

        mixer.prepare (spec);
        mixer.setWetLatency (latency);

        for (auto& e : eqSmooth) e.reset (sr, 0.05);
        airGainSmooth.reset (sr, 0.05);
        airFreqSmooth.reset (sr, 0.05);
        setEqTargets();
        for (auto& e : eqSmooth) e.setCurrentAndTargetValue (e.getTargetValue());
        airGainSmooth.setCurrentAndTargetValue (airGainSmooth.getTargetValue());
        airFreqSmooth.setCurrentAndTargetValue (airFreqSmooth.getTargetValue());

        updateColorFilters (0);
        lowShelf.prepare (spec);
        midPeak.prepare (spec);
        highShelfColor.prepare (spec);

        updateAirFilter (0);
        airShelf.prepare (spec);

        splitLow = splitHigh = 0.0f;
        lowCoeff  = 1.0f - std::exp (-juce::MathConstants<float>::twoPi * 200.0f  / (float) sr);
        highCoeff = 1.0f - std::exp (-juce::MathConstants<float>::twoPi * 2500.0f / (float) sr);
        dcCoeff   = 1.0f - std::exp (-juce::MathConstants<float>::twoPi * 15.0f   / (float) sr);
        dcState[0] = dcState[1] = 0.0f;
        for (auto& band : bands) band.reset();
        lastFocus = -1.0f;

        reverb.prepare (spec);
        preDelayLine.prepare (spec);
        preDelayLine.setMaximumDelayInSamples ((int) (sr * 0.25) + 16);
        reverbWetBuffer.setSize (2, maxBlock);

        outGain.prepare (spec);
        outGain.setRampDurationSeconds (0.02);

        const double osRate = sr * (double) oversampling.getOversamplingFactor();
        harmonySmooth.reset (osRate, 0.02);
        satSmooth.reset (osRate, 0.02);
        oddEvenSmooth.reset (osRate, 0.02);

        widthLowSmooth.reset (sr, 0.02);
        widthMidSmooth.reset (sr, 0.02);
        widthHighSmooth.reset (sr, 0.02);
        spaceMixSmooth.reset (sr, 0.02);

        harmonySmooth.setCurrentAndTargetValue (stage ("harmonyOn", "harmony") / 100.0f);
        satSmooth.setCurrentAndTargetValue (stage ("harmonyOn", "saturation") / 100.0f);
        oddEvenSmooth.setCurrentAndTargetValue (get ("oddeven") / 100.0f);
        widthLowSmooth.setCurrentAndTargetValue (stage ("widthOn", "widthLow", 100.0f) / 100.0f);
        widthMidSmooth.setCurrentAndTargetValue (stage ("widthOn", "widthMid", 100.0f) / 100.0f);
        widthHighSmooth.setCurrentAndTargetValue (stage ("widthOn", "widthHigh", 100.0f) / 100.0f);
        spaceMixSmooth.setCurrentAndTargetValue (stage ("spaceOn", "spaceMix") / 100.0f);
        mixer.setWetMixProportion (get ("bypass") > 0.5f ? 0.0f : get ("mix") / 100.0f);
        mixer.reset();
        reverb.reset();
        preDelayLine.reset();

        rmsInSq = 1e-6f;
        rmsOutSq = 1e-6f;
        autoGainLinear = 1.0f;
    }

    void releaseResources() override {}

    bool isBusesLayoutSupported (const BusesLayout& layouts) const override
    {
        return layouts.getMainInputChannelSet()  == juce::AudioChannelSet::stereo()
            && layouts.getMainOutputChannelSet() == juce::AudioChannelSet::stereo();
    }

    void processBlock (juce::AudioBuffer<float>& buffer, juce::MidiBuffer&) override
    {
        juce::ScopedNoDenormals noDenormals;
        juce::dsp::AudioBlock<float> full (buffer);

        for (size_t start = 0; start < full.getNumSamples(); start += (size_t) maxBlock)
        {
            const auto length = juce::jmin ((size_t) maxBlock, full.getNumSamples() - start);
            processChunk (full.getSubBlock (start, length));
        }
    }

    juce::AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override                       { return true; }
    const juce::String getName() const override           { return "Mbud Space"; }
    bool acceptsMidi() const override                     { return false; }
    bool producesMidi() const override                    { return false; }
    double getTailLengthSeconds() const override          { return 6.0; }
    int getNumPrograms() override                         { return 1; }
    int getCurrentProgram() override                      { return 0; }
    void setCurrentProgram (int) override                 {}
    const juce::String getProgramName (int) override      { return {}; }
    void changeProgramName (int, const juce::String&) override {}

    void getStateInformation (juce::MemoryBlock& data) override
    {
        if (auto xml = params.copyState().createXml())
            copyXmlToBinary (*xml, data);
    }

    void setStateInformation (const void* data, int size) override
    {
        if (auto xml = getXmlFromBinary (data, size))
            if (xml->hasTagName (params.state.getType()))
                params.replaceState (juce::ValueTree::fromXml (*xml));
    }

    juce::AudioProcessorValueTreeState params;
    VisualizerState visState;

private:
    static juce::AudioProcessorValueTreeState::ParameterLayout createLayout()
    {
        juce::AudioProcessorValueTreeState::ParameterLayout layout;

        auto addF = [&layout] (const char* id, const char* name, float lo, float hi, float step, float def)
        {
            layout.add (std::make_unique<juce::AudioParameterFloat> (
                juce::ParameterID { id, 1 }, name,
                juce::NormalisableRange<float> (lo, hi, step), def));
        };

        addF ("harmony",    "Warmth (%)",       0.0f, 100.0f, 0.1f, 35.0f);
        addF ("saturation", "Drive (%)",    0.0f, 100.0f, 0.1f, 25.0f);
        addF ("oddeven",    "Odd/Even (%)",      0.0f, 100.0f, 0.1f, 50.0f);

        addF ("colorLow",   "EQ Low (dB)",   -9.0f, 9.0f,   0.1f, 1.0f);
        addF ("colorMid",   "EQ Mid (dB)",   -9.0f, 9.0f,   0.1f, 0.0f);
        addF ("colorHigh",  "EQ High (dB)",  -9.0f, 9.0f,   0.1f, 1.5f);

        addF ("air",        "Air Boost (dB)",    0.0f, 12.0f,  0.1f, 2.5f);
        addF ("airFreq",    "Air Freq (Hz)",  4000.0f, 16000.0f, 10.0f, 10000.0f);

        addF ("widthLow",   "Low Width (%)",     0.0f, 200.0f, 0.5f, 80.0f);
        addF ("widthMid",   "Mid Width (%)",     0.0f, 200.0f, 0.5f, 120.0f);
        addF ("widthHigh",  "High Width (%)",    0.0f, 200.0f, 0.5f, 140.0f);

        addF ("spaceDecay", "Space Decay (s)",   0.2f, 6.0f,   0.05f, 2.2f);
        addF ("spacePre",   "Pre-Delay (ms)",    0.0f, 120.0f, 0.5f,  18.0f);
        addF ("spaceMix",   "Space Mix (%)",     0.0f, 100.0f, 0.1f,  22.0f);

        addF ("mix",        "Master Mix (%)",    0.0f, 100.0f, 0.1f, 100.0f);
        addF ("output",     "Output (dB)",     -12.0f, 12.0f,  0.1f, 0.0f);

        layout.add (std::make_unique<juce::AudioParameterBool> (
            juce::ParameterID { "autoGain", 1 }, "Auto Gain", true));

        layout.add (std::make_unique<juce::AudioParameterChoice> (
            juce::ParameterID { "flowOrder", 1 }, "Signal Flow",
            juce::StringArray {
                "SATURATE -> EQ -> AIR -> WIDTH -> SPACE",
                "SATURATE -> EQ -> AIR -> SPACE -> WIDTH",
                "EQ -> SATURATE -> AIR -> WIDTH -> SPACE",
                "WIDTH -> SATURATE -> EQ -> AIR -> SPACE"
            }, 0));

        // Harmony mengikuti key (default 0 = mati)
        addF ("focus",      "Key Focus (%)",     0.0f, 100.0f, 0.1f, 0.0f);
        layout.add (std::make_unique<juce::AudioParameterChoice> (juce::ParameterID { "key", 1 }, "Key",
            juce::StringArray { "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B" }, 0));
        layout.add (std::make_unique<juce::AudioParameterChoice> (juce::ParameterID { "scale", 1 }, "Scale",
            juce::StringArray { "Major", "Minor" }, 0));
        layout.add (std::make_unique<juce::AudioParameterBool> (
            juce::ParameterID { "bypass", 1 }, "Bypass", false));

        for (auto* id : { "harmonyOn", "colorOn", "airOn", "widthOn", "spaceOn" })
            layout.add (std::make_unique<juce::AudioParameterBool> (
                juce::ParameterID { id, 1 }, juce::String (id), true));

        return layout;
    }

    float get (const char* id) const { return params.getRawParameterValue (id)->load(); }

    // Nilai knob, atau nilai netral kalau modulnya OFF
    float stage (const char* onId, const char* id, float netral = 0.0f) const
    {
        return get (onId) > 0.5f ? get (id) : netral;
    }

    void setEqTargets()
    {
        eqSmooth[0].setTargetValue (stage ("colorOn", "colorLow"));
        eqSmooth[1].setTargetValue (stage ("colorOn", "colorMid"));
        eqSmooth[2].setTargetValue (stage ("colorOn", "colorHigh"));
        airGainSmooth.setTargetValue (stage ("airOn", "air"));
        airFreqSmooth.setTargetValue (get ("airFreq"));
    }

    void updateColorFilters (int numSamples)
    {
        const float loDb  = eqSmooth[0].skip (numSamples);
        const float midDb = eqSmooth[1].skip (numSamples);
        const float hiDb  = eqSmooth[2].skip (numSamples);

        *lowShelf.state = juce::dsp::IIR::ArrayCoefficients<float>::makeLowShelf (
            sr, 160.0f, 0.707f, juce::Decibels::decibelsToGain (loDb));
        *midPeak.state = juce::dsp::IIR::ArrayCoefficients<float>::makePeakFilter (
            sr, 1200.0f, 0.85f, juce::Decibels::decibelsToGain (midDb));
        *highShelfColor.state = juce::dsp::IIR::ArrayCoefficients<float>::makeHighShelf (
            sr, 4500.0f, 0.707f, juce::Decibels::decibelsToGain (hiDb));
    }

    void updateAirFilter (int numSamples)
    {
        const float freq = juce::jmin (airFreqSmooth.skip (numSamples), (float) sr * 0.45f);
        const float gain = juce::Decibels::decibelsToGain (airGainSmooth.skip (numSamples));
        *airShelf.state = juce::dsp::IIR::ArrayCoefficients<float>::makeHighShelf (
            sr, freq, 0.65f, gain);
    }

    struct NoteFilter
    {
        float b0 = 1, b1 = 0, b2 = 0, a2 = 0, z1[2] = {}, z2[2] = {};

        void reset() { z1[0] = z1[1] = z2[0] = z2[1] = 0.0f; }

        void set (double rate, double freq, double gainDb)
        {
            const double a = std::pow (10.0, gainDb / 40.0);
            const double w = juce::MathConstants<double>::twoPi * freq / rate;
            const double alpha = std::sin (w) / (2.0 * 17.0);
            const double a0 = 1.0 + alpha / a;
            b0 = (float) ((1.0 + alpha * a) / a0);
            b1 = (float) (-2.0 * std::cos (w) / a0);
            b2 = (float) ((1.0 - alpha * a) / a0);
            a2 = (float) ((1.0 - alpha / a) / a0);
        }

        float process (float x, int ch)
        {
            const float y = b0 * x + z1[ch];
            z1[ch] = b1 * x - b1 * y + z2[ch];
            z2[ch] = b2 * x - a2 * y;
            return y;
        }
    };

    // Tonjolkan not yang masuk key, redam yang di luar (C2 sampai B6)
    void runKeyFocus (juce::dsp::AudioBlock<float>& block)
    {
        const float focus = get ("focus") / 100.0f;
        const int key = (int) get ("key"), scale = (int) get ("scale");

        if (std::abs (focus - lastFocus) > 0.0005f || key != lastKey || scale != lastScale)
        {
            const int mask = scale == 0 ? 0xAB5 : 0x5AD;
            for (int i = 0; i < (int) bands.size(); ++i)
            {
                const int midi = 36 + i;
                const bool inKey = ((mask >> ((midi - key + 120) % 12)) & 1) != 0;
                const double freq = 440.0 * std::pow (2.0, (midi - 69) / 12.0);
                bands[(size_t) i].set (sr, juce::jmin (freq, sr * 0.45),
                                       inKey ? 3.5 * focus : -7.0 * focus);
            }
            lastFocus = focus;
            lastKey = key;
            lastScale = scale;
        }

        for (int ch = 0; ch < 2; ++ch)
        {
            auto* d = block.getChannelPointer ((size_t) ch);
            for (auto& band : bands)
                for (size_t i = 0; i < block.getNumSamples(); ++i)
                    d[i] = band.process (d[i], ch);
        }
    }

    void runStageHarmony (juce::dsp::AudioBlock<float>& block)
    {
        runKeyFocus (block);
        harmonySmooth.setTargetValue (stage ("harmonyOn", "harmony") / 100.0f);
        satSmooth.setTargetValue (stage ("harmonyOn", "saturation") / 100.0f);
        oddEvenSmooth.setTargetValue (get ("oddeven") / 100.0f);

        auto up = oversampling.processSamplesUp (block);
        const size_t n = up.getNumSamples();

        for (size_t i = 0; i < n; ++i)
        {
            const float harmAmt = harmonySmooth.getNextValue();
            const float satAmt  = satSmooth.getNextValue();
            const float oeBlend = oddEvenSmooth.getNextValue();

            const float drive = 1.0f + 4.5f * satAmt;
            const float wetMix = juce::jlimit (0.0f, 1.0f, harmAmt * 0.75f + satAmt * 0.45f);

            for (size_t ch = 0; ch < up.getNumChannels(); ++ch)
            {
                auto* d = up.getChannelPointer (ch);
                const float x = d[i];

                const float oddSig = std::tanh (drive * x) / std::sqrt (drive);
                const float xBiased = x * drive + 0.18f * harmAmt;
                const float evenSig = (std::tanh (xBiased) - std::tanh (0.18f * harmAmt)) / std::sqrt (drive);

                const float shaped = oddSig + oeBlend * (evenSig - oddSig);
                d[i] = x + wetMix * (shaped - x);
            }
        }

        oversampling.processSamplesDown (block);

        for (size_t ch = 0; ch < 2; ++ch)
        {
            auto* d = block.getChannelPointer (ch);
            for (size_t i = 0; i < block.getNumSamples(); ++i)
            {
                dcState[ch] += dcCoeff * (d[i] - dcState[ch]);
                d[i] -= dcState[ch];
            }
        }
    }

    // Koefisien diperbarui tiap 32 sample supaya putaran knob tidak "kresek"
    void runStageColor (juce::dsp::AudioBlock<float>& block)
    {
        for (size_t start = 0; start < block.getNumSamples(); start += 32)
        {
            auto part = block.getSubBlock (start, juce::jmin ((size_t) 32, block.getNumSamples() - start));
            updateColorFilters ((int) part.getNumSamples());
            juce::dsp::ProcessContextReplacing<float> ctx (part);
            lowShelf.process (ctx);
            midPeak.process (ctx);
            highShelfColor.process (ctx);
        }
    }

    void runStageAir (juce::dsp::AudioBlock<float>& block)
    {
        for (size_t start = 0; start < block.getNumSamples(); start += 32)
        {
            auto part = block.getSubBlock (start, juce::jmin ((size_t) 32, block.getNumSamples() - start));
            updateAirFilter ((int) part.getNumSamples());
            airShelf.process (juce::dsp::ProcessContextReplacing<float> (part));
        }
    }

    void runStageWidth (juce::dsp::AudioBlock<float>& block)
    {
        widthLowSmooth.setTargetValue (stage ("widthOn", "widthLow", 100.0f) / 100.0f);
        widthMidSmooth.setTargetValue (stage ("widthOn", "widthMid", 100.0f) / 100.0f);
        widthHighSmooth.setTargetValue (stage ("widthOn", "widthHigh", 100.0f) / 100.0f);

        auto* L = block.getChannelPointer (0);
        auto* R = block.getChannelPointer (1);
        const size_t n = block.getNumSamples();

        for (size_t i = 0; i < n; ++i)
        {
            const float wLo = widthLowSmooth.getNextValue();
            const float wMd = widthMidSmooth.getNextValue();
            const float wHi = widthHighSmooth.getNextValue();

            // Hanya sinyal side yang diubah, jadi di 100% suaranya utuh
            const float mid  = 0.5f * (L[i] + R[i]);
            const float side = 0.5f * (L[i] - R[i]);

            splitLow += lowCoeff * (side - splitLow);
            const float rest = side - splitLow;
            splitHigh += highCoeff * (rest - splitHigh);

            const float wide = wLo * splitLow + wMd * splitHigh + wHi * (rest - splitHigh);
            L[i] = mid + wide;
            R[i] = mid - wide;
        }
    }

    void runStageSpace (juce::dsp::AudioBlock<float>& block)
    {
        const float mixTarget = stage ("spaceOn", "spaceMix") / 100.0f;
        spaceMixSmooth.setTargetValue (mixTarget);

        const float decaySec = get ("spaceDecay");
        const float preMs    = get ("spacePre");

        juce::dsp::Reverb::Parameters revParams;
        revParams.roomSize   = juce::jlimit (0.15f, 0.96f, 0.35f + (decaySec / 6.0f) * 0.60f);
        revParams.damping    = 0.42f;
        revParams.wetLevel   = 0.33f;
        revParams.dryLevel   = 0.0f;
        revParams.width      = 1.0f;
        revParams.freezeMode = 0.0f;
        reverb.setParameters (revParams);

        const float delaySamples = juce::jlimit (1.0f, (float) (sr * 0.24), (preMs / 1000.0f) * (float) sr);
        preDelayLine.setDelay (delaySamples);

        const size_t n = block.getNumSamples();
        juce::dsp::AudioBlock<float> wetBlock (reverbWetBuffer);
        auto wetSub = wetBlock.getSubBlock (0, n);
        wetSub.copyFrom (block);

        for (size_t ch = 0; ch < 2; ++ch)
        {
            auto* w = wetSub.getChannelPointer (ch);
            for (size_t i = 0; i < n; ++i)
            {
                preDelayLine.pushSample ((int) ch, w[i]);
                w[i] = preDelayLine.popSample ((int) ch);
            }
        }

        reverb.process (juce::dsp::ProcessContextReplacing<float> (wetSub));

        for (size_t i = 0; i < n; ++i)
        {
            const float m = spaceMixSmooth.getNextValue();
            block.getChannelPointer (0)[i] += m * wetSub.getChannelPointer (0)[i];
            block.getChannelPointer (1)[i] += m * wetSub.getChannelPointer (1)[i];
        }
    }

    void processChunk (juce::dsp::AudioBlock<float> block)
    {
        const size_t n = block.getNumSamples();
        const auto* inL = block.getChannelPointer (0);
        const auto* inR = block.getChannelPointer (1);

        float peakInL = 0.0f, peakInR = 0.0f;
        float chunkInEnergy = 0.0f;
        for (size_t i = 0; i < n; ++i)
        {
            peakInL = std::max (peakInL, std::abs (inL[i]));
            peakInR = std::max (peakInR, std::abs (inR[i]));
            chunkInEnergy += 0.5f * (inL[i] * inL[i] + inR[i] * inR[i]);
        }
        visState.inLevelL.store (peakInL, std::memory_order_relaxed);
        visState.inLevelR.store (peakInR, std::memory_order_relaxed);

        const bool bypassed = get ("bypass") > 0.5f;
        mixer.setWetMixProportion (bypassed ? 0.0f : get ("mix") / 100.0f);
        mixer.pushDrySamples (block);

        setEqTargets();
        const int flow = (int) get ("flowOrder");
        switch (flow)
        {
            case 0:
                runStageHarmony (block);
                runStageColor (block);
                runStageAir (block);
                runStageWidth (block);
                runStageSpace (block);
                break;
            case 1:
                runStageHarmony (block);
                runStageColor (block);
                runStageAir (block);
                runStageSpace (block);
                runStageWidth (block);
                break;
            case 2:
                runStageColor (block);
                runStageHarmony (block);
                runStageAir (block);
                runStageWidth (block);
                runStageSpace (block);
                break;
            default:
                runStageWidth (block);
                runStageHarmony (block);
                runStageColor (block);
                runStageAir (block);
                runStageSpace (block);
                break;
        }

        const bool autoGainOn = get ("autoGain") > 0.5f;
        auto* outL = block.getChannelPointer (0);
        auto* outR = block.getChannelPointer (1);

        float chunkOutEnergy = 0.0f;
        for (size_t i = 0; i < n; ++i)
            chunkOutEnergy += 0.5f * (outL[i] * outL[i] + outR[i] * outR[i]);

        const float alpha = 1.0f - std::exp (-(float) n / ((float) sr * 0.25f));
        rmsInSq  += alpha * ((chunkInEnergy  / (float) n) - rmsInSq);
        rmsOutSq += alpha * ((chunkOutEnergy / (float) n) - rmsOutSq);

        float targetComp = 1.0f;
        if (autoGainOn && rmsOutSq > 1e-7f && rmsInSq > 1e-7f)
            targetComp = juce::jlimit (0.35f, 2.5f, std::sqrt (rmsInSq / rmsOutSq));

        for (size_t i = 0; i < n; ++i)
        {
            autoGainLinear += 0.002f * (targetComp - autoGainLinear);
            outL[i] *= autoGainLinear;
            outR[i] *= autoGainLinear;
        }
        visState.autoGainDb.store (juce::Decibels::gainToDecibels (autoGainLinear), std::memory_order_relaxed);

        mixer.mixWetSamples (block);
        outGain.setGainDecibels (bypassed ? 0.0f : get ("output"));
        outGain.process (juce::dsp::ProcessContextReplacing<float> (block));

        visState.pushSamples (outL, outR, (int) n);
    }

    juce::dsp::Oversampling<float> oversampling {
        2, 2, juce::dsp::Oversampling<float>::filterHalfBandPolyphaseIIR, true, true };
    juce::dsp::DryWetMixer<float> mixer { 1024 };

    using StereoIIR = juce::dsp::ProcessorDuplicator<juce::dsp::IIR::Filter<float>,
                                                     juce::dsp::IIR::Coefficients<float>>;
    StereoIIR lowShelf, midPeak, highShelfColor, airShelf;

    std::array<NoteFilter, 60> bands;
    float splitLow = 0.0f, splitHigh = 0.0f, lowCoeff = 0.0f, highCoeff = 0.0f;
    float dcState[2] = {}, dcCoeff = 0.0f, lastFocus = -1.0f;
    juce::SmoothedValue<float> eqSmooth[3], airGainSmooth, airFreqSmooth;
    int lastKey = 0, lastScale = 0;

    juce::dsp::Reverb reverb;
    juce::dsp::DelayLine<float, juce::dsp::DelayLineInterpolationTypes::Linear> preDelayLine { 16384 };
    juce::AudioBuffer<float> reverbWetBuffer;

    juce::dsp::Gain<float> outGain;
    juce::SmoothedValue<float> harmonySmooth, satSmooth, oddEvenSmooth;
    juce::SmoothedValue<float> widthLowSmooth, widthMidSmooth, widthHighSmooth, spaceMixSmooth;

    double sr = 44100.0;
    int maxBlock = 512;
    float rmsInSq = 1e-6f, rmsOutSq = 1e-6f, autoGainLinear = 1.0f;
};

class CockpitLookAndFeel : public juce::LookAndFeel_V4
{
public:
    void drawRotarySlider (juce::Graphics& g, int x, int y, int width, int height,
                           float sliderPos, const float rotaryStartAngle,
                           const float rotaryEndAngle, juce::Slider& slider) override
    {
        const auto bounds = juce::Rectangle<float> ((float) x, (float) y, (float) width, (float) height).reduced (4.0f);
        const float radius = juce::jmin (bounds.getWidth(), bounds.getHeight()) * 0.5f;
        const auto centre = bounds.getCentre();
        const float angle = rotaryStartAngle + sliderPos * (rotaryEndAngle - rotaryStartAngle);

        const auto accent = slider.findColour (juce::Slider::rotarySliderFillColourId);

        const float arcRadius = radius - 3.0f;
        juce::Path bgArc;
        bgArc.addCentredArc (centre.x, centre.y, arcRadius, arcRadius, 0.0f, rotaryStartAngle, rotaryEndAngle, true);
        g.setColour (juce::Colour (0xff1c232d));
        g.strokePath (bgArc, juce::PathStrokeType (3.0f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));

        if (sliderPos > 0.001f)
        {
            juce::Path valArc;
            valArc.addCentredArc (centre.x, centre.y, arcRadius, arcRadius, 0.0f, rotaryStartAngle, angle, true);

            g.setColour (accent.withAlpha (0.28f));
            g.strokePath (valArc, juce::PathStrokeType (7.0f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));

            g.setColour (accent);
            g.strokePath (valArc, juce::PathStrokeType (2.8f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
        }

        const float knobR = radius * 0.72f;
        g.setColour (juce::Colours::black.withAlpha (0.65f));
        g.fillEllipse (centre.x - knobR, centre.y - knobR + 3.5f, knobR * 2.0f, knobR * 2.0f);

        juce::ColourGradient metalGrad (juce::Colour (0xff343e4c), centre.x, centre.y - knobR,
                                        juce::Colour (0xff12171f), centre.x, centre.y + knobR, false);
        g.setGradientFill (metalGrad);
        g.fillEllipse (centre.x - knobR, centre.y - knobR, knobR * 2.0f, knobR * 2.0f);

        g.setColour (juce::Colours::white.withAlpha (0.16f));
        g.drawEllipse (centre.x - knobR, centre.y - knobR, knobR * 2.0f, knobR * 2.0f, 1.1f);

        const float innerR = knobR * 0.80f;
        g.setColour (juce::Colour (0xff0c1016));
        g.drawEllipse (centre.x - innerR, centre.y - innerR, innerR * 2.0f, innerR * 2.0f, 1.0f);

        juce::Path pointer;
        const float pLen = knobR * 0.45f;
        const float pThick = 2.4f;
        pointer.addRoundedRectangle (-pThick * 0.5f, -knobR + 3.0f, pThick, pLen, 1.0f);
        pointer.applyTransform (juce::AffineTransform::rotation (angle).translated (centre.x, centre.y));

        g.setColour (accent);
        g.fillPath (pointer);
    }
};

class CockpitViewport : public juce::Component, private juce::Timer
{
public:
    explicit CockpitViewport (VisualizerState& state) : vis (state)
    {
        fftScopeData.fill (-80.0f);
        startTimerHz (30);
    }

    void paint (juce::Graphics& g) override
    {
        auto area = getLocalBounds().toFloat();

        g.setColour (juce::Colour (0xff27313f));
        g.fillRoundedRectangle (area, 12.0f);
        g.setColour (juce::Colour (0xff495a70).withAlpha (0.45f));
        g.drawRoundedRectangle (area.reduced (0.5f), 12.0f, 1.2f);

        auto screen = area.reduced (6.0f);
        juce::ColourGradient screenBg (juce::Colour (0xff070b10), screen.getCentreX(), screen.getY(),
                                       juce::Colour (0xff0c131c), screen.getCentreX(), screen.getBottom(), false);
        g.setGradientFill (screenBg);
        g.fillRoundedRectangle (screen, 8.0f);

        g.setColour (juce::Colours::black.withAlpha (0.8f));
        g.drawRoundedRectangle (screen.reduced (0.5f), 8.0f, 2.5f);

        auto specArea  = screen.removeFromLeft (screen.getWidth() * 0.68f).reduced (12.0f, 10.0f);
        auto scopeArea = screen.reduced (10.0f);

        drawGrid (g, specArea);
        drawSpectrum (g, specArea);
        drawVectorscope (g, scopeArea);
    }

private:
    void timerCallback() override
    {
        if (vis.fftReady.load (std::memory_order_acquire))
        {
            std::array<float, VisualizerState::fftSize * 2> work {};
            std::copy (vis.fftBuffer.begin(), vis.fftBuffer.end(), work.begin());
            vis.fftReady.store (false, std::memory_order_release);

            window.multiplyWithWindowingTable (work.data(), VisualizerState::fftSize);
            forwardFFT.performFrequencyOnlyForwardTransform (work.data());

            for (int i = 0; i < numBins; ++i)
            {
                const float prop = (float) i / (float) numBins;
                const int bin = juce::jlimit (1, VisualizerState::fftSize / 2 - 1,
                                              (int) std::pow ((float) (VisualizerState::fftSize / 2), prop));
                const float db = juce::Decibels::gainToDecibels (work[(size_t) bin] / (float) VisualizerState::fftSize, -80.0f);
                fftScopeData[(size_t) i] = fftScopeData[(size_t) i] * 0.68f + db * 0.32f;
            }
        }
        repaint();
    }

    void drawGrid (juce::Graphics& g, juce::Rectangle<float> r)
    {
        g.setColour (juce::Colour (0xff1a2634).withAlpha (0.55f));
        for (int i = 1; i < 4; ++i)
        {
            const float y = r.getY() + (r.getHeight() * (float) i) / 4.0f;
            g.drawHorizontalLine ((int) y, r.getX(), r.getRight());
        }
        for (int i = 1; i < 6; ++i)
        {
            const float x = r.getX() + (r.getWidth() * (float) i) / 6.0f;
            g.drawVerticalLine ((int) x, r.getY(), r.getBottom());
        }

        g.setColour (juce::Colour (0xff5c738c));
        g.setFont (10.0f);
        g.drawText ("MULTIDIMENSIONAL SPECTRAL & PHASE TELEMETRY", r.getX(), r.getY() - 2.0f, r.getWidth(), 12.0f, juce::Justification::topLeft);
    }

    void drawSpectrum (juce::Graphics& g, juce::Rectangle<float> r)
    {
        juce::Path strokePath, fillPath;
        fillPath.startNewSubPath (r.getX(), r.getBottom());

        for (int i = 0; i < numBins; ++i)
        {
            const float normX = (float) i / (float) (numBins - 1);
            const float normY = juce::jmap (juce::jlimit (-80.0f, 0.0f, fftScopeData[(size_t) i]), -80.0f, 0.0f, 0.0f, 1.0f);
            const float px = r.getX() + normX * r.getWidth();
            const float py = r.getBottom() - normY * (r.getHeight() - 14.0f);

            if (i == 0)
                strokePath.startNewSubPath (px, py);
            else
                strokePath.lineTo (px, py);

            fillPath.lineTo (px, py);
        }

        fillPath.lineTo (r.getRight(), r.getBottom());
        fillPath.closeSubPath();

        juce::ColourGradient fillGrad (juce::Colour (0xff2ce6ff).withAlpha (0.35f), r.getX(), r.getY(),
                                       juce::Colour (0xff9b5cff).withAlpha (0.04f), r.getRight(), r.getBottom(), false);
        g.setGradientFill (fillGrad);
        g.fillPath (fillPath);

        juce::ColourGradient lineGrad (juce::Colour (0xff38f2ff), r.getX(), r.getY(),
                                       juce::Colour (0xffb967ff), r.getRight(), r.getY(), false);
        g.setGradientFill (lineGrad);
        g.strokePath (strokePath, juce::PathStrokeType (1.8f));
    }

    void drawVectorscope (juce::Graphics& g, juce::Rectangle<float> r)
    {
        const float size = juce::jmin (r.getWidth(), r.getHeight()) - 8.0f;
        const auto c = r.getCentre();
        const float rad = size * 0.5f;

        g.setColour (juce::Colour (0xff233346).withAlpha (0.7f));
        g.drawEllipse (c.x - rad, c.y - rad, size, size, 1.0f);
        g.drawEllipse (c.x - rad * 0.5f, c.y - rad * 0.5f, rad, rad, 1.0f);
        g.drawLine (c.x - rad * 0.7f, c.y - rad * 0.7f, c.x + rad * 0.7f, c.y + rad * 0.7f, 0.8f);
        g.drawLine (c.x - rad * 0.7f, c.y + rad * 0.7f, c.x + rad * 0.7f, c.y - rad * 0.7f, 0.8f);

        juce::Path phasePath;
        for (int i = 0; i < VisualizerState::scopePoints; ++i)
        {
            const float l = vis.scopeL[(size_t) i];
            const float right = vis.scopeR[(size_t) i];
            const float mid  = (l + right) * 0.707f;
            const float side = (l - right) * 0.707f;

            const float px = juce::jlimit (c.x - rad, c.x + rad, c.x + side * rad * 1.4f);
            const float py = juce::jlimit (c.y - rad, c.y + rad, c.y - mid  * rad * 1.4f);

            if (i == 0) phasePath.startNewSubPath (px, py);
            else        phasePath.lineTo (px, py);
        }

        g.setColour (juce::Colour (0xff38f2ff).withAlpha (0.25f));
        g.strokePath (phasePath, juce::PathStrokeType (3.5f));
        g.setColour (juce::Colour (0xff7df9ff));
        g.strokePath (phasePath, juce::PathStrokeType (1.3f));
    }

    VisualizerState& vis;
    static constexpr int numBins = 96;
    std::array<float, numBins> fftScopeData {};
    juce::dsp::FFT forwardFFT { VisualizerState::fftOrder };
    juce::dsp::WindowingFunction<float> window { VisualizerState::fftSize, juce::dsp::WindowingFunction<float>::hann };
};

class StereoMeter : public juce::Component, private juce::Timer
{
public:
    StereoMeter (std::atomic<float>& lRef, std::atomic<float>& rRef, juce::String titleText)
        : levelL (lRef), levelR (rRef), title (std::move (titleText))
    {
        startTimerHz (30);
    }

    void paint (juce::Graphics& g) override
    {
        auto area = getLocalBounds().toFloat();
        g.setColour (juce::Colour (0xff8a9cb0));
        g.setFont (juce::Font (10.5f, juce::Font::bold));
        g.drawText (title, area.removeFromTop (16.0f), juce::Justification::centred);

        auto meterBox = area.reduced (6.0f, 4.0f);
        g.setColour (juce::Colour (0xff090d13));
        g.fillRoundedRectangle (meterBox, 4.0f);
        g.setColour (juce::Colour (0xff24303e));
        g.drawRoundedRectangle (meterBox, 4.0f, 1.0f);

        auto inner = meterBox.reduced (4.0f);
        const float barW = (inner.getWidth() - 3.0f) * 0.5f;
        drawBar (g, inner.removeFromLeft (barW), smoothL);
        inner.removeFromLeft (3.0f);
        drawBar (g, inner, smoothR);
    }

private:
    void timerCallback() override
    {
        const float targetL = levelL.load (std::memory_order_relaxed);
        const float targetR = levelR.load (std::memory_order_relaxed);
        smoothL = targetL > smoothL ? targetL : smoothL * 0.86f;
        smoothR = targetR > smoothR ? targetR : smoothR * 0.86f;
        repaint();
    }

    void drawBar (juce::Graphics& g, juce::Rectangle<float> r, float val)
    {
        const float db = juce::Decibels::gainToDecibels (val, -60.0f);
        const float norm = juce::jmap (juce::jlimit (-60.0f, 0.0f, db), -60.0f, 0.0f, 0.0f, 1.0f);
        const int numSegs = 22;
        const float segH = (r.getHeight() - (float) (numSegs - 1) * 1.5f) / (float) numSegs;

        for (int i = 0; i < numSegs; ++i)
        {
            const float thresh = (float) i / (float) numSegs;
            const float y = r.getBottom() - (float) (i + 1) * segH - (float) i * 1.5f;
            juce::Colour c = (i > 18) ? juce::Colour (0xffff4d6d)
                           : (i > 14) ? juce::Colour (0xffffbe0b)
                                      : juce::Colour (0xff00f5d4);
            g.setColour (norm >= thresh ? c : c.withAlpha (0.12f));
            g.fillRoundedRectangle (r.getX(), y, r.getWidth(), segH, 1.0f);
        }
    }

    std::atomic<float>& levelL;
    std::atomic<float>& levelR;
    juce::String title;
    float smoothL = 0.0f, smoothR = 0.0f;
};

class MbudSpaceEditor : public juce::AudioProcessorEditor, private juce::Timer
{
public:
    explicit MbudSpaceEditor (MbudSpaceProcessor& p)
        : AudioProcessorEditor (&p),
          proc (p),
          viewport (p.visState),
          inMeter (p.visState.inLevelL, p.visState.inLevelR, "INPUT"),
          outMeter (p.visState.outLevelL, p.visState.outLevelR, "OUTPUT")
    {
        setLookAndFeel (&cockpitLnf);
        setSize (980, 620);

        addAndMakeVisible (viewport);
        addAndMakeVisible (inMeter);
        addAndMakeVisible (outMeter);

        flowBox.addItem ("SATURATE -> EQ -> AIR -> WIDTH -> SPACE", 1);
        flowBox.addItem ("SATURATE -> EQ -> AIR -> SPACE -> WIDTH", 2);
        flowBox.addItem ("EQ -> SATURATE -> AIR -> WIDTH -> SPACE", 3);
        flowBox.addItem ("WIDTH -> SATURATE -> EQ -> AIR -> SPACE", 4);
        flowBox.setColour (juce::ComboBox::backgroundColourId, juce::Colour (0xff121922));
        flowBox.setColour (juce::ComboBox::textColourId, juce::Colour (0xff7df9ff));
        flowBox.setColour (juce::ComboBox::outlineColourId, juce::Colour (0xff2d4258));
        addAndMakeVisible (flowBox);
        flowAtt = std::make_unique<juce::AudioProcessorValueTreeState::ComboBoxAttachment> (proc.params, "flowOrder", flowBox);

        autoGainBtn.setButtonText ("AUTO GAIN");
        autoGainBtn.setClickingTogglesState (true);
        autoGainBtn.setColour (juce::TextButton::buttonColourId, juce::Colour (0xff161e28));
        autoGainBtn.setColour (juce::TextButton::buttonOnColourId, juce::Colour (0xffd4a338));
        autoGainBtn.setColour (juce::TextButton::textColourOffId, juce::Colour (0xff8a9cb0));
        autoGainBtn.setColour (juce::TextButton::textColourOnId, juce::Colour (0xff0b0f14));
        addAndMakeVisible (autoGainBtn);
        autoGainAtt = std::make_unique<juce::AudioProcessorValueTreeState::ButtonAttachment> (proc.params, "autoGain", autoGainBtn);

        const juce::Colour cCyan    (0xff2ce6ff);
        const juce::Colour cAmber   (0xffffb703);
        const juce::Colour cSky     (0xff60a5fa);
        const juce::Colour cMagenta (0xffd946ef);
        const juce::Colour cTeal    (0xff14b8a6);
        const juce::Colour cGold    (0xffeab308);

        setupKnob (harmonyKnob, "harmony",    "WARMTH",    cCyan);
        setupKnob (satKnob,     "saturation", "DRIVE", cCyan);
        setupKnob (oddEvenKnob, "oddeven",    "ODD/EVEN",   cCyan);

        setupKnob (cLowKnob,    "colorLow",   "LOW",        cAmber);
        setupKnob (cMidKnob,    "colorMid",   "MID",        cAmber);
        setupKnob (cHighKnob,   "colorHigh",  "HIGH",       cAmber);

        setupKnob (airKnob,     "air",        "AIR BOOST",  cSky);
        setupKnob (airFreqKnob, "airFreq",    "FREQ",       cSky);

        setupKnob (wLowKnob,    "widthLow",   "LOW W",      cMagenta);
        setupKnob (wMidKnob,    "widthMid",   "MID W",      cMagenta);
        setupKnob (wHighKnob,   "widthHigh",  "HIGH W",     cMagenta);

        setupKnob (spDecayKnob, "spaceDecay", "DECAY",      cTeal);
        setupKnob (spPreKnob,   "spacePre",   "PRE-DELAY",  cTeal);
        setupKnob (spMixKnob,   "spaceMix",   "SPACE MIX",  cTeal);

        setupKnob (mixKnob,     "mix",        "MIX",        cGold);
        setupKnob (outKnob,     "output",     "OUTPUT",     cGold);

        setupKnob (focusKnob, "focus", "KEY FOCUS", cCyan);

        for (auto* box : { &keyBox, &scaleBox })
        {
            box->setColour (juce::ComboBox::backgroundColourId, juce::Colour (0xff121922));
            box->setColour (juce::ComboBox::textColourId, juce::Colour (0xff7df9ff));
            box->setColour (juce::ComboBox::outlineColourId, juce::Colour (0xff2d4258));
            addAndMakeVisible (*box);
        }
        keyBox.addItemList ({ "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B" }, 1);
        scaleBox.addItemList ({ "Major", "Minor" }, 1);
        keyAtt = std::make_unique<juce::AudioProcessorValueTreeState::ComboBoxAttachment> (proc.params, "key", keyBox);
        scaleAtt = std::make_unique<juce::AudioProcessorValueTreeState::ComboBoxAttachment> (proc.params, "scale", scaleBox);

        bypassBtn.setButtonText ("BYPASS");
        bypassBtn.setClickingTogglesState (true);
        bypassBtn.setColour (juce::TextButton::buttonColourId, juce::Colour (0xff161e28));
        bypassBtn.setColour (juce::TextButton::buttonOnColourId, juce::Colour (0xffff4d6d));
        bypassBtn.setColour (juce::TextButton::textColourOffId, juce::Colour (0xff8a9cb0));
        bypassBtn.setColour (juce::TextButton::textColourOnId, juce::Colour (0xff0b0f14));
        addAndMakeVisible (bypassBtn);
        bypassAtt = std::make_unique<juce::AudioProcessorValueTreeState::ButtonAttachment> (proc.params, "bypass", bypassBtn);

        const juce::Colour warnaModul[5] = { cCyan, cAmber, cSky, cMagenta, cTeal };
        const char* const idModul[5] = { "harmonyOn", "colorOn", "airOn", "widthOn", "spaceOn" };
        for (int i = 0; i < 5; ++i)
        {
            auto& b = onBtn[i];
            b.setClickingTogglesState (true);
            b.setColour (juce::TextButton::buttonColourId, juce::Colour (0xff161e28));
            b.setColour (juce::TextButton::buttonOnColourId, warnaModul[i]);
            b.setColour (juce::TextButton::textColourOffId, juce::Colour (0xff8a9cb0));
            b.setColour (juce::TextButton::textColourOnId, juce::Colour (0xff0b0f14));
            b.onStateChange = [&b] { b.setButtonText (b.getToggleState() ? "ON" : "OFF"); };
            addAndMakeVisible (b);
            onAtt[i] = std::make_unique<juce::AudioProcessorValueTreeState::ButtonAttachment> (proc.params, idModul[i], b);
            b.setButtonText (b.getToggleState() ? "ON" : "OFF");
        }

        presetBox.addItemList ({ "Netral", "Vokal Bening", "Vokal Hangat", "Drum Tebal",
                                 "Gitar Lebar", "Master Halus", "Pad Mengawang" }, 1);
        presetBox.setTextWhenNothingSelected ("Pilih preset");
        presetBox.setColour (juce::ComboBox::backgroundColourId, juce::Colour (0xff121922));
        presetBox.setColour (juce::ComboBox::textColourId, juce::Colour (0xff7df9ff));
        presetBox.setColour (juce::ComboBox::outlineColourId, juce::Colour (0xff2d4258));
        presetBox.onChange = [this] { applyPreset (presetBox.getSelectedId() - 1); };
        addAndMakeVisible (presetBox);

        startTimerHz (15);
    }

    ~MbudSpaceEditor() override
    {
        setLookAndFeel (nullptr);
    }

    void paint (juce::Graphics& g) override
    {
        auto bounds = getLocalBounds().toFloat();

        juce::ColourGradient chassis (juce::Colour (0xff10151d), 0.0f, 0.0f,
                                      juce::Colour (0xff090c11), 0.0f, bounds.getBottom(), false);
        g.setGradientFill (chassis);
        g.fillAll();

        g.setColour (juce::Colour (0xffd4a338).withAlpha (0.45f));
        g.drawRoundedRectangle (bounds.reduced (2.0f), 8.0f, 1.2f);

        auto header = bounds.removeFromTop (52.0f);
        g.setColour (juce::Colour (0xffe2e8f0));
        g.setFont (juce::Font (22.0f, juce::Font::bold));
        g.drawText ("MBUD SPACE", header.reduced (24.0f, 0.0f), juce::Justification::centredLeft);

        g.setColour (juce::Colour (0xff38f2ff));
        g.setFont (juce::Font (13.0f, juce::Font::bold));
        g.drawText ("v0.4  |  UFO COCKPIT MULTI-STAGE ENHANCER", header.reduced (175.0f, 0.0f), juce::Justification::centredLeft);

        auto flowCapsule = juce::Rectangle<float> (140.0f, 56.0f, getWidth() - 280.0f, 44.0f);
        g.setColour (juce::Colour (0xff161f2b).withAlpha (0.85f));
        g.fillRoundedRectangle (flowCapsule, 22.0f);
        g.setColour (juce::Colour (0xff38f2ff).withAlpha (0.35f));
        g.drawRoundedRectangle (flowCapsule, 22.0f, 1.0f);

        g.setColour (juce::Colour (0xff8a9cb0));
        g.setFont (juce::Font (10.5f, juce::Font::bold));
        g.drawText ("SIGNAL FLOW", flowCapsule.getX() + 18.0f, flowCapsule.getY(), 90.0f, flowCapsule.getHeight(), juce::Justification::centredLeft);

        const float agDb = proc.visState.autoGainDb.load (std::memory_order_relaxed);
        g.setColour (juce::Colour (0xffd4a338));
        g.setFont (juce::Font (10.5f, juce::Font::bold));
        g.drawText ("COMP: " + juce::String (agDb, 1) + " dB",
                    flowCapsule.getRight() - 205.0f, flowCapsule.getY(), 85.0f, flowCapsule.getHeight(), juce::Justification::centredRight);

        auto deck = juce::Rectangle<float> (78.0f, 342.0f, getWidth() - 156.0f, 264.0f);
        g.setColour (juce::Colour (0xff121822));
        g.fillRoundedRectangle (deck, 14.0f);
        g.setColour (juce::Colour (0xff2b3849));
        g.drawRoundedRectangle (deck, 14.0f, 1.0f);

        const char* modTitles[5] = { "SATURATION", "TONE EQ", "AIR", "3-BAND WIDTH", "SPACE / REVERB" };
        const juce::Colour modColors[5] = {
            juce::Colour (0xff2ce6ff), juce::Colour (0xffffb703),
            juce::Colour (0xff60a5fa), juce::Colour (0xffd946ef), juce::Colour (0xff14b8a6)
        };

        const float cardW = (deck.getWidth() - 48.0f) / 5.0f;
        for (int i = 0; i < 5; ++i)
        {
            auto card = juce::Rectangle<float> (deck.getX() + 8.0f + (float) i * (cardW + 8.0f),
                                                deck.getY() + 8.0f, cardW, deck.getHeight() - 68.0f);
            g.setColour (juce::Colour (0xff0c1118));
            g.fillRoundedRectangle (card, 10.0f);
            g.setColour (modColors[i].withAlpha (0.28f));
            g.drawRoundedRectangle (card, 10.0f, 1.0f);

            g.setColour (modColors[i]);
            g.setFont (juce::Font (11.5f, juce::Font::bold));
            g.drawText (modTitles[i], card.getX() + 9.0f, card.getY() + 6.0f, card.getWidth() - 44.0f, 18.0f, juce::Justification::centredLeft);
        }
    }

    void resized() override
    {
        inMeter.setBounds  (14, 62, 54, 540);
        outMeter.setBounds (getWidth() - 68, 62, 54, 540);

        flowBox.setBounds     (250, 65, 360, 26);
        autoGainBtn.setBounds (getWidth() - 255, 65, 100, 26);

        viewport.setBounds (78, 110, getWidth() - 156, 222);

        const int deckX = 78;
        const int deckY = 342;
        const int deckW = getWidth() - 156;
        const int cardW = (deckW - 48) / 5;

        auto cardBounds = [&] (int idx)
        {
            return juce::Rectangle<int> (deckX + 8 + idx * (cardW + 8), deckY + 30, cardW, 162);
        };

        {
            auto c = cardBounds (0);
            placeKnob (harmonyKnob, c.removeFromTop (88).reduced (18, 2));
            auto row = c.reduced (4, 2);
            placeKnob (satKnob,     row.removeFromLeft (row.getWidth() / 2));
            placeKnob (oddEvenKnob, row);
        }

        {
            auto c = cardBounds (1);
            placeKnob (cMidKnob,  c.removeFromTop (88).reduced (18, 2));
            auto row = c.reduced (4, 2);
            placeKnob (cLowKnob,  row.removeFromLeft (row.getWidth() / 2));
            placeKnob (cHighKnob, row);
        }

        {
            auto c = cardBounds (2);
            placeKnob (airKnob,     c.removeFromTop (94).reduced (14, 2));
            placeKnob (airFreqKnob, c.reduced (26, 2));
        }

        {
            auto c = cardBounds (3);
            placeKnob (wHighKnob, c.removeFromTop (88).reduced (18, 2));
            auto row = c.reduced (4, 2);
            placeKnob (wLowKnob, row.removeFromLeft (row.getWidth() / 2));
            placeKnob (wMidKnob, row);
        }

        {
            auto c = cardBounds (4);
            placeKnob (spMixKnob,   c.removeFromTop (88).reduced (18, 2));
            auto row = c.reduced (4, 2);
            placeKnob (spDecayKnob, row.removeFromLeft (row.getWidth() / 2));
            placeKnob (spPreKnob,   row);
        }

        auto footer = juce::Rectangle<int> (deckX + 16, deckY + 202, deckW - 32, 56);
        auto leftMaster  = footer.removeFromLeft (200);
        auto rightMaster = footer.removeFromRight (200);
        placeKnobHorizontal (mixKnob, leftMaster);
        placeKnobHorizontal (outKnob, rightMaster);

        bypassBtn.setBounds (getWidth() - 178, 14, 100, 26);
        presetBox.setBounds (getWidth() - 360, 14, 170, 26);
        for (int i = 0; i < 5; ++i)
            onBtn[i].setBounds (deckX + 8 + i * (cardW + 8) + cardW - 38, deckY + 14, 32, 17);
        keyBox.setBounds (footer.getX() + 40, footer.getY() + 14, 70, 26);
        scaleBox.setBounds (footer.getX() + 118, footer.getY() + 14, 100, 26);
        placeKnobHorizontal (focusKnob, footer.withTrimmedLeft (234));
    }

private:
    struct KnobUnit
    {
        juce::Slider slider;
        juce::Label label;
        std::unique_ptr<juce::AudioProcessorValueTreeState::SliderAttachment> att;
    };

    void setupKnob (KnobUnit& k, const char* paramId, const char* title, juce::Colour accent)
    {
        k.slider.setSliderStyle (juce::Slider::RotaryHorizontalVerticalDrag);
        k.slider.setTextBoxStyle (juce::Slider::TextBoxBelow, false, 56, 12);
        k.slider.setColour (juce::Slider::textBoxTextColourId, juce::Colour (0xffe2e8f0));
        k.slider.setColour (juce::Slider::textBoxOutlineColourId, juce::Colours::transparentBlack);
        k.slider.setColour (juce::Slider::rotarySliderFillColourId, accent);
        addAndMakeVisible (k.slider);

        k.label.setText (title, juce::dontSendNotification);
        k.label.setJustificationType (juce::Justification::centred);
        k.label.setFont (juce::Font (9.8f, juce::Font::bold));
        k.label.setColour (juce::Label::textColourId, juce::Colour (0xff94a3b8));
        addAndMakeVisible (k.label);

        k.att = std::make_unique<juce::AudioProcessorValueTreeState::SliderAttachment> (proc.params, paramId, k.slider);
        k.slider.textFromValueFunction = [] (double v) { return juce::String (juce::roundToInt (v * 10.0) / 10.0); };
        k.slider.updateText();
    }

    static void placeKnob (KnobUnit& k, juce::Rectangle<int> area)
    {
        k.label.setBounds (area.removeFromBottom (14));
        k.slider.setBounds (area);
    }

    static void placeKnobHorizontal (KnobUnit& k, juce::Rectangle<int> area)
    {
        k.slider.setBounds (area.removeFromLeft (54));
        k.label.setJustificationType (juce::Justification::centredLeft);
        k.label.setBounds (area.reduced (6, 0));
    }

    void timerCallback() override { repaint(); }

    // Preset tidak mengubah Key, Scale, Key Focus, Mix, dan Output
    void applyPreset (int index)
    {
        if (index < 0)
            return;

        const char* const ids[] = { "harmony", "saturation", "oddeven", "colorLow", "colorMid", "colorHigh",
                                    "air", "airFreq", "widthLow", "widthMid", "widthHigh",
                                    "spaceDecay", "spacePre", "spaceMix" };
        static const float presets[7][14] = {
            {  0,  0, 50,  0.0f,  0.0f, 0.0f, 0.0f, 10000, 100, 100, 100, 2.0f, 15,  0 },
            { 20, 15, 60, -1.5f,  0.5f, 2.0f, 4.0f, 11000, 100, 105, 120, 1.6f, 35, 14 },
            { 45, 30, 75,  1.5f,  1.0f, 0.0f, 1.5f, 10000, 100, 105, 115, 1.4f, 25, 12 },
            { 35, 60, 35,  3.0f, -1.5f, 2.0f, 2.0f,  9000,  60, 115, 130, 0.8f,  8,  8 },
            { 25, 25, 55, -1.0f,  1.0f, 1.5f, 3.0f,  9000,  80, 150, 170, 1.8f, 20, 18 },
            { 12, 10, 50,  0.5f,  0.0f, 0.5f, 1.5f, 13000,  80, 108, 118, 1.0f, 10,  3 },
            { 30, 20, 60,  0.0f, -1.0f, 1.5f, 5.0f, 10000,  90, 150, 180, 4.5f, 45, 55 } };

        auto set = [this] (const char* id, float value)
        {
            auto* p = proc.params.getParameter (id);
            p->beginChangeGesture();
            p->setValueNotifyingHost (p->convertTo0to1 (value));
            p->endChangeGesture();
        };

        for (int i = 0; i < 14; ++i)
            set (ids[i], presets[index][i]);
        for (auto* id : { "harmonyOn", "colorOn", "airOn", "widthOn", "spaceOn" })
            set (id, 1.0f);
    }

    juce::ComboBox presetBox;
    juce::TextButton onBtn[5];
    std::unique_ptr<juce::AudioProcessorValueTreeState::ButtonAttachment> onAtt[5];

    MbudSpaceProcessor& proc;
    CockpitLookAndFeel cockpitLnf;
    CockpitViewport viewport;
    StereoMeter inMeter, outMeter;

    juce::ComboBox flowBox;
    std::unique_ptr<juce::AudioProcessorValueTreeState::ComboBoxAttachment> flowAtt;

    juce::TextButton autoGainBtn;
    std::unique_ptr<juce::AudioProcessorValueTreeState::ButtonAttachment> autoGainAtt;

    KnobUnit harmonyKnob, satKnob, oddEvenKnob;
    KnobUnit cLowKnob, cMidKnob, cHighKnob;
    KnobUnit airKnob, airFreqKnob;
    KnobUnit wLowKnob, wMidKnob, wHighKnob;
    KnobUnit spDecayKnob, spPreKnob, spMixKnob;
    KnobUnit mixKnob, outKnob, focusKnob;
    juce::ComboBox keyBox, scaleBox;
    juce::TextButton bypassBtn;
    std::unique_ptr<juce::AudioProcessorValueTreeState::ComboBoxAttachment> keyAtt, scaleAtt;
    std::unique_ptr<juce::AudioProcessorValueTreeState::ButtonAttachment> bypassAtt;
};

juce::AudioProcessorEditor* MbudSpaceProcessor::createEditor()
{
    return new MbudSpaceEditor (*this);
}

juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter()
{
    return new MbudSpaceProcessor();
}
