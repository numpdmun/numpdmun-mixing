#include juce_audio_processorsjuce_audio_processors.h
#include juce_dspjuce_dsp.h
#include array
#include atomic
#include cmath
#include vector

struct VisualizerState
{
    static constexpr int fftOrder = 10;
    static constexpr int fftSize  = 1  fftOrder;
    static constexpr int scopePoints = 128;

    stdatomicfloat inLevelL  { 0.0f }, inLevelR  { 0.0f };
    stdatomicfloat outLevelL { 0.0f }, outLevelR { 0.0f };
    stdatomicfloat autoGainDb { 0.0f };

    stdarrayfloat, fftSize fftBuffer {};
    stdatomicint fftIndex { 0 };
    stdatomicbool fftReady { false };

    stdarrayfloat, scopePoints scopeL {};
    stdarrayfloat, scopePoints scopeR {};
    stdatomicint scopeIndex { 0 };

    void pushSamples (const float left, const float right, int numSamples) noexcept
    {
        float peakInL = 0.0f, peakInR = 0.0f;
        int idx = fftIndex.load (stdmemory_order_relaxed);
        int sIdx = scopeIndex.load (stdmemory_order_relaxed);

        for (int i = 0; i  numSamples; ++i)
        {
            const float l = left[i];
            const float r = right[i];
            peakInL = stdmax (peakInL, stdabs (l));
            peakInR = stdmax (peakInR, stdabs (r));

            if (! fftReady.load (stdmemory_order_acquire))
            {
                fftBuffer[(size_t) idx++] = 0.5f  (l + r);
                if (idx = fftSize)
                {
                    idx = 0;
                    fftReady.store (true, stdmemory_order_release);
                }
            }

            if ((i & 3) == 0)
            {
                scopeL[(size_t) sIdx] = l;
                scopeR[(size_t) sIdx] = r;
                sIdx = (sIdx + 1) % scopePoints;
            }
        }

        fftIndex.store (idx, stdmemory_order_relaxed);
        scopeIndex.store (sIdx, stdmemory_order_relaxed);
        outLevelL.store (peakInL, stdmemory_order_relaxed);
        outLevelR.store (peakInR, stdmemory_order_relaxed);
    }
};

class MbudSpaceProcessor  public juceAudioProcessor
{
public
    MbudSpaceProcessor()
         AudioProcessor (BusesProperties()
              .withInput  (Input,  juceAudioChannelSetstereo(), true)
              .withOutput (Output, juceAudioChannelSetstereo(), true)),
          params (this, nullptr, PARAMS, createLayout())
    {
    }

    void prepareToPlay (double sampleRate, int samplesPerBlock) override
    {
        sr = sampleRate;
        maxBlock = jucejmax (1, samplesPerBlock);
        jucedspProcessSpec spec { sr, (juceuint32) maxBlock, 2 };

        oversampling.reset();
        oversampling.initProcessing ((size_t) maxBlock);
        const float latency = oversampling.getLatencyInSamples();
        setLatencySamples (juceroundToInt (latency));

        mixer.prepare (spec);
        mixer.setWetLatency (latency);

        updateColorFilters();
        lowShelf.prepare (spec);
        midPeak.prepare (spec);
        highShelfColor.prepare (spec);

        updateAirFilter();
        airShelf.prepare (spec);

        for (int ch = 0; ch  2; ++ch)
        {
            lpLow1[ch].prepare ({ sr, (juceuint32) maxBlock, 1 });
            lpLow2[ch].prepare ({ sr, (juceuint32) maxBlock, 1 });
            hpLow1[ch].prepare ({ sr, (juceuint32) maxBlock, 1 });
            hpLow2[ch].prepare ({ sr, (juceuint32) maxBlock, 1 });

            lpHigh1[ch].prepare ({ sr, (juceuint32) maxBlock, 1 });
            lpHigh2[ch].prepare ({ sr, (juceuint32) maxBlock, 1 });
            hpHigh1[ch].prepare ({ sr, (juceuint32) maxBlock, 1 });
            hpHigh2[ch].prepare ({ sr, (juceuint32) maxBlock, 1 });
        }
        updateCrossoverCoeffs();

        reverb.prepare (spec);
        preDelayLine.prepare (spec);
        preDelayLine.setMaximumDelayInSamples ((int) (sr  0.25) + 16);
        reverbWetBuffer.setSize (2, maxBlock);

        outGain.prepare (spec);
        outGain.setRampDurationSeconds (0.02);

        const double osRate = sr  (double) oversampling.getOversamplingFactor();
        harmonySmooth.reset (osRate, 0.02);
        satSmooth.reset (osRate, 0.02);
        oddEvenSmooth.reset (osRate, 0.02);

        widthLowSmooth.reset (sr, 0.02);
        widthMidSmooth.reset (sr, 0.02);
        widthHighSmooth.reset (sr, 0.02);
        spaceMixSmooth.reset (sr, 0.02);

        rmsInSq = 1e-6f;
        rmsOutSq = 1e-6f;
        autoGainLinear = 1.0f;
    }

    void releaseResources() override {}

    bool isBusesLayoutSupported (const BusesLayout& layouts) const override
    {
        return layouts.getMainInputChannelSet()  == juceAudioChannelSetstereo()
            && layouts.getMainOutputChannelSet() == juceAudioChannelSetstereo();
    }

    void processBlock (juceAudioBufferfloat& buffer, juceMidiBuffer&) override
    {
        juceScopedNoDenormals noDenormals;
        jucedspAudioBlockfloat full (buffer);

        for (size_t start = 0; start  full.getNumSamples(); start += (size_t) maxBlock)
        {
            const auto length = jucejmin ((size_t) maxBlock, full.getNumSamples() - start);
            processChunk (full.getSubBlock (start, length));
        }
    }

    juceAudioProcessorEditor createEditor() override;
    bool hasEditor() const override                       { return true; }
    const juceString getName() const override           { return Mbud Space; }
    bool acceptsMidi() const override                     { return false; }
    bool producesMidi() const override                    { return false; }
    double getTailLengthSeconds() const override          { return 2.5; }
    int getNumPrograms() override                         { return 1; }
    int getCurrentProgram() override                      { return 0; }
    void setCurrentProgram (int) override                 {}
    const juceString getProgramName (int) override      { return {}; }
    void changeProgramName (int, const juceString&) override {}

    void getStateInformation (juceMemoryBlock& data) override
    {
        if (auto xml = params.copyState().createXml())
            copyXmlToBinary (xml, data);
    }

    void setStateInformation (const void data, int size) override
    {
        if (auto xml = getXmlFromBinary (data, size))
            if (xml-hasTagName (params.state.getType()))
                params.replaceState (juceValueTreefromXml (xml));
    }

    juceAudioProcessorValueTreeState params;
    VisualizerState visState;

private
    static juceAudioProcessorValueTreeStateParameterLayout createLayout()
    {
        juceAudioProcessorValueTreeStateParameterLayout layout;

        auto addF = [&layout] (const char id, const char name, float lo, float hi, float step, float def)
        {
            layout.add (stdmake_uniquejuceAudioParameterFloat (
                juceParameterID { id, 1 }, name,
                juceNormalisableRangefloat (lo, hi, step), def));
        };

        addF (harmony,    Harmony (%),       0.0f, 100.0f, 0.1f, 35.0f);
        addF (saturation, Saturation (%),    0.0f, 100.0f, 0.1f, 25.0f);
        addF (oddeven,    OddEven (%),      0.0f, 100.0f, 0.1f, 50.0f);

        addF (colorLow,   Color Low (dB),   -9.0f, 9.0f,   0.1f, 1.0f);
        addF (colorMid,   Color Mid (dB),   -9.0f, 9.0f,   0.1f, 0.0f);
        addF (colorHigh,  Color High (dB),  -9.0f, 9.0f,   0.1f, 1.5f);

        addF (air,        Air Boost (dB),    0.0f, 12.0f,  0.1f, 2.5f);
        addF (airFreq,    Air Freq (Hz),  4000.0f, 16000.0f, 10.0f, 10000.0f);

        addF (widthLow,   Low Width (%),     0.0f, 200.0f, 0.5f, 80.0f);
        addF (widthMid,   Mid Width (%),     0.0f, 200.0f, 0.5f, 120.0f);
        addF (widthHigh,  High Width (%),    0.0f, 200.0f, 0.5f, 140.0f);

        addF (spaceDecay, Space Decay (s),   0.2f, 6.0f,   0.05f, 2.2f);
        addF (spacePre,   Pre-Delay (ms),    0.0f, 120.0f, 0.5f,  18.0f);
        addF (spaceMix,   Space Mix (%),     0.0f, 100.0f, 0.1f,  22.0f);

        addF (mix,        Master Mix (%),    0.0f, 100.0f, 0.1f, 100.0f);
        addF (output,     Output (dB),     -12.0f, 12.0f,  0.1f, 0.0f);

        layout.add (stdmake_uniquejuceAudioParameterBool (
            juceParameterID { autoGain, 1 }, Auto Gain, true));

        layout.add (stdmake_uniquejuceAudioParameterChoice (
            juceParameterID { flowOrder, 1 }, Signal Flow,
            juceStringArray {
                HARMONY - COLOR - AIR - WIDTH - SPACE,
                HARMONY - COLOR - AIR - SPACE - WIDTH,
                COLOR - HARMONY - AIR - WIDTH - SPACE,
                WIDTH - HARMONY - COLOR - AIR - SPACE
            }, 0));

        return layout;
    }

    float get (const char id) const { return params.getRawParameterValue (id)-load(); }

    void updateColorFilters()
    {
        const float loDb  = get (colorLow);
        const float midDb = get (colorMid);
        const float hiDb  = get (colorHigh);

        lowShelf.state = jucedspIIRArrayCoefficientsfloatmakeLowShelf (
            sr, 160.0f, 0.707f, juceDecibelsdecibelsToGain (loDb));
        midPeak.state = jucedspIIRArrayCoefficientsfloatmakePeakFilter (
            sr, 1200.0f, 0.85f, juceDecibelsdecibelsToGain (midDb));
        highShelfColor.state = jucedspIIRArrayCoefficientsfloatmakeHighShelf (
            sr, 4500.0f, 0.707f, juceDecibelsdecibelsToGain (hiDb));
    }

    void updateAirFilter()
    {
        const float freq = jucejmin (get (airFreq), (float) sr  0.45f);
        const float gain = juceDecibelsdecibelsToGain (get (air));
        airShelf.state = jucedspIIRArrayCoefficientsfloatmakeHighShelf (
            sr, freq, 0.65f, gain);
    }

    void updateCrossoverCoeffs()
    {
        auto lp1 = jucedspIIRCoefficientsfloatmakeLowPass (sr, 200.0f);
        auto hp1 = jucedspIIRCoefficientsfloatmakeHighPass (sr, 200.0f);
        auto lp2 = jucedspIIRCoefficientsfloatmakeLowPass (sr, 2500.0f);
        auto hp2 = jucedspIIRCoefficientsfloatmakeHighPass (sr, 2500.0f);

        for (int ch = 0; ch  2; ++ch)
        {
            lpLow1[ch].coefficients = lp1;
            lpLow2[ch].coefficients = lp1;
            hpLow1[ch].coefficients = hp1;
            hpLow2[ch].coefficients = hp1;

            lpHigh1[ch].coefficients = lp2;
            lpHigh2[ch].coefficients = lp2;
            hpHigh1[ch].coefficients = hp2;
            hpHigh2[ch].coefficients = hp2;
        }
    }

    void runStageHarmony (jucedspAudioBlockfloat& block)
    {
        harmonySmooth.setTargetValue (get (harmony)  100.0f);
        satSmooth.setTargetValue (get (saturation)  100.0f);
        oddEvenSmooth.setTargetValue (get (oddeven)  100.0f);

        auto up = oversampling.processSamplesUp (block);
        const size_t n = up.getNumSamples();

        for (size_t i = 0; i  n; ++i)
        {
            const float harmAmt = harmonySmooth.getNextValue();
            const float satAmt  = satSmooth.getNextValue();
            const float oeBlend = oddEvenSmooth.getNextValue();

            const float drive = 1.0f + 4.5f  satAmt;
            const float wetMix = jucejlimit (0.0f, 1.0f, harmAmt  0.75f + satAmt  0.45f);

            for (size_t ch = 0; ch  up.getNumChannels(); ++ch)
            {
                auto d = up.getChannelPointer (ch);
                const float x = d[i];

                const float oddSig = stdtanh (drive  x)  stdsqrt (drive);
                const float xBiased = x  drive + 0.18f  harmAmt;
                const float evenSig = (stdtanh (xBiased) - stdtanh (0.18f  harmAmt))  stdsqrt (drive);

                const float shaped = oddSig + oeBlend  (evenSig - oddSig);
                d[i] = x + wetMix  (shaped - x);
            }
        }

        oversampling.processSamplesDown (block);
    }

    void runStageColor (jucedspAudioBlockfloat& block)
    {
        updateColorFilters();
        jucedspProcessContextReplacingfloat ctx (block);
        lowShelf.process (ctx);
        midPeak.process (ctx);
        highShelfColor.process (ctx);
    }

    void runStageAir (jucedspAudioBlockfloat& block)
    {
        updateAirFilter();
        airShelf.process (jucedspProcessContextReplacingfloat (block));
    }

    void runStageWidth (jucedspAudioBlockfloat& block)
    {
        widthLowSmooth.setTargetValue (get (widthLow)  100.0f);
        widthMidSmooth.setTargetValue (get (widthMid)  100.0f);
        widthHighSmooth.setTargetValue (get (widthHigh)  100.0f);

        auto L = block.getChannelPointer (0);
        auto R = block.getChannelPointer (1);
        const size_t n = block.getNumSamples();

        for (size_t i = 0; i  n; ++i)
        {
            const float wLo = widthLowSmooth.getNextValue();
            const float wMd = widthMidSmooth.getNextValue();
            const float wHi = widthHighSmooth.getNextValue();

            float bandLo[2], bandMid[2], bandHi[2];
            const float inSmp[2] = { L[i], R[i] };

            for (int ch = 0; ch  2; ++ch)
            {
                const float lo = lpLow2[ch].processSample (lpLow1[ch].processSample (inSmp[ch]));
                const float aboveLo = hpLow2[ch].processSample (hpLow1[ch].processSample (inSmp[ch]));

                const float md = lpHigh2[ch].processSample (lpHigh1[ch].processSample (aboveLo));
                const float hi = hpHigh2[ch].processSample (hpHigh1[ch].processSample (aboveLo));

                bandLo[ch]  = lo;
                bandMid[ch] = md;
                bandHi[ch]  = hi;
            }

            auto widen = [] (float l, float r, float w, float& outL, float& outR)
            {
                const float m = 0.5f  (l + r);
                const float s = 0.5f  (l - r)  w;
                outL = m + s;
                outR = m - s;
            };

            float loL, loR, mdL, mdR, hiL, hiR;
            widen (bandLo[0],  bandLo[1],  wLo, loL, loR);
            widen (bandMid[0], bandMid[1], wMd, mdL, mdR);
            widen (bandHi[0],  bandHi[1],  wHi, hiL, hiR);

            L[i] = loL + mdL + hiL;
            R[i] = loR + mdR + hiR;
        }
    }

    void runStageSpace (jucedspAudioBlockfloat& block)
    {
        const float mixTarget = get (spaceMix)  100.0f;
        spaceMixSmooth.setTargetValue (mixTarget);

        if (mixTarget = 0.0001f && ! spaceMixSmooth.isSmoothing())
            return;

        const float decaySec = get (spaceDecay);
        const float preMs    = get (spacePre);

        jucedspReverbParameters revParams;
        revParams.roomSize   = jucejlimit (0.15f, 0.96f, 0.35f + (decaySec  6.0f)  0.60f);
        revParams.damping    = 0.42f;
        revParams.wetLevel   = 0.85f;
        revParams.dryLevel   = 0.0f;
        revParams.width      = 1.0f;
        revParams.freezeMode = 0.0f;
        reverb.setParameters (revParams);

        const float delaySamples = jucejlimit (1.0f, (float) (sr  0.24), (preMs  1000.0f)  (float) sr);
        preDelayLine.setDelay (delaySamples);

        const size_t n = block.getNumSamples();
        jucedspAudioBlockfloat wetBlock (reverbWetBuffer);
        auto wetSub = wetBlock.getSubBlock (0, n);
        wetSub.copyFrom (block);

        for (size_t ch = 0; ch  2; ++ch)
        {
            auto w = wetSub.getChannelPointer (ch);
            for (size_t i = 0; i  n; ++i)
            {
                preDelayLine.pushSample ((int) ch, w[i]);
                w[i] = preDelayLine.popSample ((int) ch);
            }
        }

        reverb.process (jucedspProcessContextReplacingfloat (wetSub));

        for (size_t i = 0; i  n; ++i)
        {
            const float m = spaceMixSmooth.getNextValue();
            block.getChannelPointer (0)[i] += m  wetSub.getChannelPointer (0)[i];
            block.getChannelPointer (1)[i] += m  wetSub.getChannelPointer (1)[i];
        }
    }

    void processChunk (jucedspAudioBlockfloat block)
    {
        const size_t n = block.getNumSamples();
        const auto inL = block.getChannelPointer (0);
        const auto inR = block.getChannelPointer (1);

        float peakInL = 0.0f, peakInR = 0.0f;
        float chunkInEnergy = 0.0f;
        for (size_t i = 0; i  n; ++i)
        {
            peakInL = stdmax (peakInL, stdabs (inL[i]));
            peakInR = stdmax (peakInR, stdabs (inR[i]));
            chunkInEnergy += 0.5f  (inL[i]  inL[i] + inR[i]  inR[i]);
        }
        visState.inLevelL.store (peakInL, stdmemory_order_relaxed);
        visState.inLevelR.store (peakInR, stdmemory_order_relaxed);

        mixer.setWetMixProportion (get (mix)  100.0f);
        mixer.pushDrySamples (block);

        const int flow = (int) get (flowOrder);
        switch (flow)
        {
            case 0
                runStageHarmony (block);
                runStageColor (block);
                runStageAir (block);
                runStageWidth (block);
                runStageSpace (block);
                break;
            case 1
                runStageHarmony (block);
                runStageColor (block);
                runStageAir (block);
                runStageSpace (block);
                runStageWidth (block);
                break;
            case 2
                runStageColor (block);
                runStageHarmony (block);
                runStageAir (block);
                runStageWidth (block);
                runStageSpace (block);
                break;
            default
                runStageWidth (block);
                runStageHarmony (block);
                runStageColor (block);
                runStageAir (block);
                runStageSpace (block);
                break;
        }

        mixer.mixWetSamples (block);

        const bool autoGainOn = get (autoGain)  0.5f;
        auto outL = block.getChannelPointer (0);
        auto outR = block.getChannelPointer (1);

        float chunkOutEnergy = 0.0f;
        for (size_t i = 0; i  n; ++i)
            chunkOutEnergy += 0.5f  (outL[i]  outL[i] + outR[i]  outR[i]);

        const float alpha = 1.0f - stdexp (-(float) n  ((float) sr  0.25f));
        rmsInSq  += alpha  ((chunkInEnergy   (float) n) - rmsInSq);
        rmsOutSq += alpha  ((chunkOutEnergy  (float) n) - rmsOutSq);

        float targetComp = 1.0f;
        if (autoGainOn && rmsOutSq  1e-7f && rmsInSq  1e-7f)
            targetComp = jucejlimit (0.35f, 2.5f, stdsqrt (rmsInSq  rmsOutSq));

        for (size_t i = 0; i  n; ++i)
        {
            autoGainLinear += 0.002f  (targetComp - autoGainLinear);
            outL[i] = autoGainLinear;
            outR[i] = autoGainLinear;
        }
        visState.autoGainDb.store (juceDecibelsgainToDecibels (autoGainLinear), stdmemory_order_relaxed);

        outGain.setGainDecibels (get (output));
        outGain.process (jucedspProcessContextReplacingfloat (block));

        visState.pushSamples (outL, outR, (int) n);
    }

    jucedspOversamplingfloat oversampling {
        2, 2, jucedspOversamplingfloatfilterHalfBandPolyphaseIIR, true, true };
    jucedspDryWetMixerfloat mixer { 1024 };

    using StereoIIR = jucedspProcessorDuplicatorjucedspIIRFilterfloat,
                                                     jucedspIIRCoefficientsfloat;
    StereoIIR lowShelf, midPeak, highShelfColor, airShelf;

    jucedspIIRFilterfloat lpLow1[2], lpLow2[2], hpLow1[2], hpLow2[2];
    jucedspIIRFilterfloat lpHigh1[2], lpHigh2[2], hpHigh1[2], hpHigh2[2];

    jucedspReverb reverb;
    jucedspDelayLinefloat, jucedspDelayLineInterpolationTypesLinear preDelayLine { 16384 };
    juceAudioBufferfloat reverbWetBuffer;

    jucedspGainfloat outGain;
    juceSmoothedValuefloat harmonySmooth, satSmooth, oddEvenSmooth;
    juceSmoothedValuefloat widthLowSmooth, widthMidSmooth, widthHighSmooth, spaceMixSmooth;

    double sr = 44100.0;
    int maxBlock = 512;
    float rmsInSq = 1e-6f, rmsOutSq = 1e-6f, autoGainLinear = 1.0f;
};

class CockpitLookAndFeel  public juceLookAndFeel_V4
{
public
    void drawRotarySlider (juceGraphics& g, int x, int y, int width, int height,
                           float sliderPos, const float rotaryStartAngle,
                           const float rotaryEndAngle, juceSlider& slider) override
    {
        const auto bounds = juceRectanglefloat ((float) x, (float) y, (float) width, (float) height).reduced (4.0f);
        const float radius = jucejmin (bounds.getWidth(), bounds.getHeight())  0.5f;
        const auto centre = bounds.getCentre();
        const float angle = rotaryStartAngle + sliderPos  (rotaryEndAngle - rotaryStartAngle);

        const auto accent = slider.findColour (juceSliderrotarySliderFillColourId);

        const float arcRadius = radius - 3.0f;
        jucePath bgArc;
        bgArc.addCentredArc (centre.x, centre.y, arcRadius, arcRadius, 0.0f, rotaryStartAngle, rotaryEndAngle, true);
        g.setColour (juceColour (0xff1c232d));
        g.strokePath (bgArc, jucePathStrokeType (3.0f, jucePathStrokeTypecurved, jucePathStrokeTyperounded));

        if (sliderPos  0.001f)
        {
            jucePath valArc;
            valArc.addCentredArc (centre.x, centre.y, arcRadius, arcRadius, 0.0f, rotaryStartAngle, angle, true);

            g.setColour (accent.withAlpha (0.28f));
            g.strokePath (valArc, jucePathStrokeType (7.0f, jucePathStrokeTypecurved, jucePathStrokeTyperounded));

            g.setColour (accent);
            g.strokePath (valArc, jucePathStrokeType (2.8f, jucePathStrokeTypecurved, jucePathStrokeTyperounded));
        }

        const float knobR = radius  0.72f;
        g.setColour (juceColoursblack.withAlpha (0.65f));
        g.fillEllipse (centre.x - knobR, centre.y - knobR + 3.5f, knobR  2.0f, knobR  2.0f);

        juceColourGradient metalGrad (juceColour (0xff343e4c), centre.x, centre.y - knobR,
                                        juceColour (0xff12171f), centre.x, centre.y + knobR, false);
        g.setGradientFill (metalGrad);
        g.fillEllipse (centre.x - knobR, centre.y - knobR, knobR  2.0f, knobR  2.0f);

        g.setColour (juceColourswhite.withAlpha (0.16f));
        g.drawEllipse (centre.x - knobR, centre.y - knobR, knobR  2.0f, knobR  2.0f, 1.1f);

        const float innerR = knobR  0.80f;
        g.setColour (juceColour (0xff0c1016));
        g.drawEllipse (centre.x - innerR, centre.y - innerR, innerR  2.0f, innerR  2.0f, 1.0f);

        jucePath pointer;
        const float pLen = knobR  0.45f;
        const float pThick = 2.4f;
        pointer.addRoundedRectangle (-pThick  0.5f, -knobR + 3.0f, pThick, pLen, 1.0f);
        pointer.applyTransform (juceAffineTransformrotation (angle).translated (centre.x, centre.y));

        g.setColour (accent);
        g.fillPath (pointer);
    }
};

class CockpitViewport  public juceComponent, private juceTimer
{
public
    explicit CockpitViewport (VisualizerState& state)  vis (state)
    {
        fftScopeData.fill (-80.0f);
        startTimerHz (30);
    }

    void paint (juceGraphics& g) override
    {
        auto area = getLocalBounds().toFloat();

        g.setColour (juceColour (0xff27313f));
        g.fillRoundedRectangle (area, 12.0f);
        g.setColour (juceColour (0xff495a70).withAlpha (0.45f));
        g.drawRoundedRectangle (area.reduced (0.5f), 12.0f, 1.2f);

        auto screen = area.reduced (6.0f);
        juceColourGradient screenBg (juceColour (0xff070b10), screen.getCentreX(), screen.getY(),
                                       juceColour (0xff0c131c), screen.getCentreX(), screen.getBottom(), false);
        g.setGradientFill (screenBg);
        g.fillRoundedRectangle (screen, 8.0f);

        g.setColour (juceColoursblack.withAlpha (0.8f));
        g.drawRoundedRectangle (screen.reduced (0.5f), 8.0f, 2.5f);

        auto specArea  = screen.removeFromLeft (screen.getWidth()  0.68f).reduced (12.0f, 10.0f);
        auto scopeArea = screen.reduced (10.0f);

        drawGrid (g, specArea);
        drawSpectrum (g, specArea);
        drawVectorscope (g, scopeArea);
    }

private
    void timerCallback() override
    {
        if (vis.fftReady.load (stdmemory_order_acquire))
        {
            stdarrayfloat, VisualizerStatefftSize  2 work {};
            stdcopy (vis.fftBuffer.begin(), vis.fftBuffer.end(), work.begin());
            vis.fftReady.store (false, stdmemory_order_release);

            window.multiplyWithWindowingTable (work.data(), VisualizerStatefftSize);
            forwardFFT.performFrequencyOnlyForwardTransform (work.data());

            for (int i = 0; i  numBins; ++i)
            {
                const float prop = (float) i  (float) numBins;
                const int bin = jucejlimit (1, VisualizerStatefftSize  2 - 1,
                                              (int) stdpow ((float) (VisualizerStatefftSize  2), prop));
                const float db = juceDecibelsgainToDecibels (work[(size_t) bin]  (float) VisualizerStatefftSize, -80.0f);
                fftScopeData[(size_t) i] = fftScopeData[(size_t) i]  0.68f + db  0.32f;
            }
        }
        repaint();
    }

    void drawGrid (juceGraphics& g, juceRectanglefloat r)
    {
        g.setColour (juceColour (0xff1a2634).withAlpha (0.55f));
        for (int i = 1; i  4; ++i)
        {
            const float y = r.getY() + (r.getHeight()  (float) i)  4.0f;
            g.drawHorizontalLine ((int) y, r.getX(), r.getRight());
        }
        for (int i = 1; i  6; ++i)
        {
            const float x = r.getX() + (r.getWidth()  (float) i)  6.0f;
            g.drawVerticalLine ((int) x, r.getY(), r.getBottom());
        }

        g.setColour (juceColour (0xff5c738c));
        g.setFont (10.0f);
        g.drawText (MULTIDIMENSIONAL SPECTRAL & PHASE TELEMETRY, r.getX(), r.getY() - 2.0f, r.getWidth(), 12.0f, juceJustificationtopLeft);
    }

    void drawSpectrum (juceGraphics& g, juceRectanglefloat r)
    {
        jucePath strokePath, fillPath;
        fillPath.startNewSubPath (r.getX(), r.getBottom());

        for (int i = 0; i  numBins; ++i)
        {
            const float normX = (float) i  (float) (numBins - 1);
            const float normY = jucejmap (jucejlimit (-80.0f, 0.0f, fftScopeData[(size_t) i]), -80.0f, 0.0f, 0.0f, 1.0f);
            const float px = r.getX() + normX  r.getWidth();
            const float py = r.getBottom() - normY  (r.getHeight() - 14.0f);

            if (i == 0)
                strokePath.startNewSubPath (px, py);
            else
                strokePath.lineTo (px, py);

            fillPath.lineTo (px, py);
        }

        fillPath.lineTo (r.getRight(), r.getBottom());
        fillPath.closeSubPath();

        juceColourGradient fillGrad (juceColour (0xff2ce6ff).withAlpha (0.35f), r.getX(), r.getY(),
                                       juceColour (0xff9b5cff).withAlpha (0.04f), r.getRight(), r.getBottom(), false);
        g.setGradientFill (fillGrad);
        g.fillPath (fillPath);

        juceColourGradient lineGrad (juceColour (0xff38f2ff), r.getX(), r.getY(),
                                       juceColour (0xffb967ff), r.getRight(), r.getY(), false);
        g.setGradientFill (lineGrad);
        g.strokePath (strokePath, jucePathStrokeType (1.8f));
    }

    void drawVectorscope (juceGraphics& g, juceRectanglefloat r)
    {
        const float size = jucejmin (r.getWidth(), r.getHeight()) - 8.0f;
        const auto c = r.getCentre();
        const float rad = size  0.5f;

        g.setColour (juceColour (0xff233346).withAlpha (0.7f));
        g.drawEllipse (c.x - rad, c.y - rad, size, size, 1.0f);
        g.drawEllipse (c.x - rad  0.5f, c.y - rad  0.5f, rad, rad, 1.0f);
        g.drawLine (c.x - rad  0.7f, c.y - rad  0.7f, c.x + rad  0.7f, c.y + rad  0.7f, 0.8f);
        g.drawLine (c.x - rad  0.7f, c.y + rad  0.7f, c.x + rad  0.7f, c.y - rad  0.7f, 0.8f);

        jucePath phasePath;
        for (int i = 0; i  VisualizerStatescopePoints; ++i)
        {
            const float l = vis.scopeL[(size_t) i];
            const float right = vis.scopeR[(size_t) i];
            const float mid  = (l + right)  0.707f;
            const float side = (l - right)  0.707f;

            const float px = jucejlimit (c.x - rad, c.x + rad, c.x + side  rad  1.4f);
            const float py = jucejlimit (c.y - rad, c.y + rad, c.y - mid   rad  1.4f);

            if (i == 0) phasePath.startNewSubPath (px, py);
            else        phasePath.lineTo (px, py);
        }

        g.setColour (juceColour (0xff38f2ff).withAlpha (0.25f));
        g.strokePath (phasePath, jucePathStrokeType (3.5f));
        g.setColour (juceColour (0xff7df9ff));
        g.strokePath (phasePath, jucePathStrokeType (1.3f));
    }

    VisualizerState& vis;
    static constexpr int numBins = 96;
    stdarrayfloat, numBins fftScopeData {};
    jucedspFFT forwardFFT { VisualizerStatefftOrder };
    jucedspWindowingFunctionfloat window { VisualizerStatefftSize, jucedspWindowingFunctionfloathann };
};

class StereoMeter  public juceComponent, private juceTimer
{
public
    StereoMeter (stdatomicfloat& lRef, stdatomicfloat& rRef, juceString titleText)
         levelL (lRef), levelR (rRef), title (stdmove (titleText))
    {
        startTimerHz (30);
    }

    void paint (juceGraphics& g) override
    {
        auto area = getLocalBounds().toFloat();
        g.setColour (juceColour (0xff8a9cb0));
        g.setFont (juceFont (10.5f, juceFontbold));
        g.drawText (title, area.removeFromTop (16.0f), juceJustificationcentred);

        auto meterBox = area.reduced (6.0f, 4.0f);
        g.setColour (juceColour (0xff090d13));
        g.fillRoundedRectangle (meterBox, 4.0f);
        g.setColour (juceColour (0xff24303e));
        g.drawRoundedRectangle (meterBox, 4.0f, 1.0f);

        auto inner = meterBox.reduced (4.0f);
        const float barW = (inner.getWidth() - 3.0f)  0.5f;
        drawBar (g, inner.removeFromLeft (barW), smoothL);
        inner.removeFromLeft (3.0f);
        drawBar (g, inner, smoothR);
    }

private
    void timerCallback() override
    {
        const float targetL = levelL.load (stdmemory_order_relaxed);
        const float targetR = levelR.load (stdmemory_order_relaxed);
        smoothL = targetL  smoothL  targetL  smoothL  0.86f;
        smoothR = targetR  smoothR  targetR  smoothR  0.86f;
        repaint();
    }

    void drawBar (juceGraphics& g, juceRectanglefloat r, float val)
    {
        const float db = juceDecibelsgainToDecibels (val, -60.0f);
        const float norm = jucejmap (jucejlimit (-60.0f, 0.0f, db), -60.0f, 0.0f, 0.0f, 1.0f);
        const int numSegs = 22;
        const float segH = (r.getHeight() - (float) (numSegs - 1)  1.5f)  (float) numSegs;

        for (int i = 0; i  numSegs; ++i)
        {
            const float thresh = (float) i  (float) numSegs;
            const float y = r.getBottom() - (float) (i + 1)  segH - (float) i  1.5f;
            juceColour c = (i  18)  juceColour (0xffff4d6d)
                            (i  14)  juceColour (0xffffbe0b)
                                       juceColour (0xff00f5d4);
            g.setColour (norm = thresh  c  c.withAlpha (0.12f));
            g.fillRoundedRectangle (r.getX(), y, r.getWidth(), segH, 1.0f);
        }
    }

    stdatomicfloat& levelL;
    stdatomicfloat& levelR;
    juceString title;
    float smoothL = 0.0f, smoothR = 0.0f;
};

class MbudSpaceEditor  public juceAudioProcessorEditor, private juceTimer
{
public
    explicit MbudSpaceEditor (MbudSpaceProcessor& p)
         AudioProcessorEditor (&p),
          proc (p),
          viewport (p.visState),
          inMeter (p.visState.inLevelL, p.visState.inLevelR, INPUT),
          outMeter (p.visState.outLevelL, p.visState.outLevelR, OUTPUT)
    {
        setLookAndFeel (&cockpitLnf);
        setSize (980, 620);

        addAndMakeVisible (viewport);
        addAndMakeVisible (inMeter);
        addAndMakeVisible (outMeter);

        flowBox.addItem (HARMONY - COLOR - AIR - WIDTH - SPACE, 1);
        flowBox.addItem (HARMONY - COLOR - AIR - SPACE - WIDTH, 2);
        flowBox.addItem (COLOR - HARMONY - AIR - WIDTH - SPACE, 3);
        flowBox.addItem (WIDTH - HARMONY - COLOR - AIR - SPACE, 4);
        flowBox.setColour (juceComboBoxbackgroundColourId, juceColour (0xff121922));
        flowBox.setColour (juceComboBoxtextColourId, juceColour (0xff7df9ff));
        flowBox.setColour (juceComboBoxoutlineColourId, juceColour (0xff2d4258));
        addAndMakeVisible (flowBox);
        flowAtt = stdmake_uniquejuceAudioProcessorValueTreeStateComboBoxAttachment (proc.params, flowOrder, flowBox);

        autoGainBtn.setButtonText (AUTO GAIN);
        autoGainBtn.setClickingTogglesState (true);
        autoGainBtn.setColour (juceTextButtonbuttonColourId, juceColour (0xff161e28));
        autoGainBtn.setColour (juceTextButtonbuttonOnColourId, juceColour (0xffd4a338));
        autoGainBtn.setColour (juceTextButtontextColourOffId, juceColour (0xff8a9cb0));
        autoGainBtn.setColour (juceTextButtontextColourOnId, juceColour (0xff0b0f14));
        addAndMakeVisible (autoGainBtn);
        autoGainAtt = stdmake_uniquejuceAudioProcessorValueTreeStateButtonAttachment (proc.params, autoGain, autoGainBtn);

        const juceColour cCyan    (0xff2ce6ff);
        const juceColour cAmber   (0xffffb703);
        const juceColour cSky     (0xff60a5fa);
        const juceColour cMagenta (0xffd946ef);
        const juceColour cTeal    (0xff14b8a6);
        const juceColour cGold    (0xffeab308);

        setupKnob (harmonyKnob, harmony,    HARMONY,    cCyan);
        setupKnob (satKnob,     saturation, SATURATION, cCyan);
        setupKnob (oddEvenKnob, oddeven,    ODDEVEN,   cCyan);

        setupKnob (cLowKnob,    colorLow,   LOW,        cAmber);
        setupKnob (cMidKnob,    colorMid,   MID,        cAmber);
        setupKnob (cHighKnob,   colorHigh,  HIGH,       cAmber);

        setupKnob (airKnob,     air,        AIR BOOST,  cSky);
        setupKnob (airFreqKnob, airFreq,    FREQ,       cSky);

        setupKnob (wLowKnob,    widthLow,   LOW W,      cMagenta);
        setupKnob (wMidKnob,    widthMid,   MID W,      cMagenta);
        setupKnob (wHighKnob,   widthHigh,  HIGH W,     cMagenta);

        setupKnob (spDecayKnob, spaceDecay, DECAY,      cTeal);
        setupKnob (spPreKnob,   spacePre,   PRE-DELAY,  cTeal);
        setupKnob (spMixKnob,   spaceMix,   SPACE MIX,  cTeal);

        setupKnob (mixKnob,     mix,        MIX,        cGold);
        setupKnob (outKnob,     output,     OUTPUT,     cGold);

        startTimerHz (15);
    }

    ~MbudSpaceEditor() override
    {
        setLookAndFeel (nullptr);
    }

    void paint (juceGraphics& g) override
    {
        auto bounds = getLocalBounds().toFloat();

        juceColourGradient chassis (juceColour (0xff10151d), 0.0f, 0.0f,
                                      juceColour (0xff090c11), 0.0f, bounds.getBottom(), false);
        g.setGradientFill (chassis);
        g.fillAll();

        g.setColour (juceColour (0xffd4a338).withAlpha (0.45f));
        g.drawRoundedRectangle (bounds.reduced (2.0f), 8.0f, 1.2f);

        auto header = bounds.removeFromTop (52.0f);
        g.setColour (juceColour (0xffe2e8f0));
        g.setFont (juceFont (22.0f, juceFontbold));
        g.drawText (MBUD SPACE, header.reduced (24.0f, 0.0f), juceJustificationcentredLeft);

        g.setColour (juceColour (0xff38f2ff));
        g.setFont (juceFont (13.0f, juceFontbold));
        g.drawText (v0.2    UFO COCKPIT MULTI-STAGE ENHANCER, header.reduced (175.0f, 0.0f), juceJustificationcentredLeft);

        g.setColour (juceColour (0xff94a3b8));
        g.setFont (juceFont (11.0f));
        g.drawText (VST3 BOUTIQUE SERIES, header.reduced (24.0f, 0.0f), juceJustificationcentredRight);

        auto flowCapsule = juceRectanglefloat (140.0f, 56.0f, getWidth() - 280.0f, 44.0f);
        g.setColour (juceColour (0xff161f2b).withAlpha (0.85f));
        g.fillRoundedRectangle (flowCapsule, 22.0f);
        g.setColour (juceColour (0xff38f2ff).withAlpha (0.35f));
        g.drawRoundedRectangle (flowCapsule, 22.0f, 1.0f);

        g.setColour (juceColour (0xff8a9cb0));
        g.setFont (juceFont (10.5f, juceFontbold));
        g.drawText (SIGNAL FLOW, flowCapsule.getX() + 18.0f, flowCapsule.getY(), 90.0f, flowCapsule.getHeight(), juceJustificationcentredLeft);

        const float agDb = proc.visState.autoGainDb.load (stdmemory_order_relaxed);
        g.setColour (juceColour (0xffd4a338));
        g.setFont (juceFont (10.5f, juceFontbold));
        g.drawText (COMP  + juceString (agDb, 1) +  dB,
                    flowCapsule.getRight() - 205.0f, flowCapsule.getY(), 85.0f, flowCapsule.getHeight(), juceJustificationcentredRight);

        auto deck = juceRectanglefloat (78.0f, 342.0f, getWidth() - 156.0f, 264.0f);
        g.setColour (juceColour (0xff121822));
        g.fillRoundedRectangle (deck, 14.0f);
        g.setColour (juceColour (0xff2b3849));
        g.drawRoundedRectangle (deck, 14.0f, 1.0f);

        const char modTitles[5] = { HARMONY, COLOR  TONE, AIR, 3-BAND WIDTH, SPACE  REVERB };
        const juceColour modColors[5] = {
            juceColour (0xff2ce6ff), juceColour (0xffffb703),
            juceColour (0xff60a5fa), juceColour (0xffd946ef), juceColour (0xff14b8a6)
        };

        const float cardW = (deck.getWidth() - 48.0f)  5.0f;
        for (int i = 0; i  5; ++i)
        {
            auto card = juceRectanglefloat (deck.getX() + 8.0f + (float) i  (cardW + 8.0f),
                                                deck.getY() + 8.0f, cardW, deck.getHeight() - 68.0f);
            g.setColour (juceColour (0xff0c1118));
            g.fillRoundedRectangle (card, 10.0f);
            g.setColour (modColors[i].withAlpha (0.28f));
            g.drawRoundedRectangle (card, 10.0f, 1.0f);

            g.setColour (modColors[i]);
            g.setFont (juceFont (11.5f, juceFontbold));
            g.drawText (modTitles[i], card.getX(), card.getY() + 6.0f, card.getWidth(), 18.0f, juceJustificationcentred);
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
        const int cardW = (deckW - 48)  5;

        auto cardBounds = [&] (int idx)
        {
            return juceRectangleint (deckX + 8 + idx  (cardW + 8), deckY + 30, cardW, 162);
        };

        {
            auto c = cardBounds (0);
            placeKnob (harmonyKnob, c.removeFromTop (88).reduced (18, 2));
            auto row = c.reduced (4, 2);
            placeKnob (satKnob,     row.removeFromLeft (row.getWidth()  2));
            placeKnob (oddEvenKnob, row);
        }

        {
            auto c = cardBounds (1);
            placeKnob (cMidKnob,  c.removeFromTop (88).reduced (18, 2));
            auto row = c.reduced (4, 2);
            placeKnob (cLowKnob,  row.removeFromLeft (row.getWidth()  2));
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
            placeKnob (wLowKnob, row.removeFromLeft (row.getWidth()  2));
            placeKnob (wMidKnob, row);
        }

        {
            auto c = cardBounds (4);
            placeKnob (spMixKnob,   c.removeFromTop (88).reduced (18, 2));
            auto row = c.reduced (4, 2);
            placeKnob (spDecayKnob, row.removeFromLeft (row.getWidth()  2));
            placeKnob (spPreKnob,   row);
        }

        auto footer = juceRectangleint (deckX + 16, deckY + 202, deckW - 32, 56);
        auto leftMaster  = footer.removeFromLeft (200);
        auto rightMaster = footer.removeFromRight (200);
        placeKnobHorizontal (mixKnob, leftMaster);
        placeKnobHorizontal (outKnob, rightMaster);
    }

private
    struct KnobUnit
    {
        juceSlider slider;
        juceLabel label;
        stdunique_ptrjuceAudioProcessorValueTreeStateSliderAttachment att;
    };

    void setupKnob (KnobUnit& k, const char paramId, const char title, juceColour accent)
    {
        k.slider.setSliderStyle (juceSliderRotaryHorizontalVerticalDrag);
        k.slider.setTextBoxStyle (juceSliderNoTextBox, false, 0, 0);
        k.slider.setColour (juceSliderrotarySliderFillColourId, accent);
        k.slider.setPopupDisplayEnabled (true, true, this);
        addAndMakeVisible (k.slider);

        k.label.setText (title, jucedontSendNotification);
        k.label.setJustificationType (juceJustificationcentred);
        k.label.setFont (juceFont (9.8f, juceFontbold));
        k.label.setColour (juceLabeltextColourId, juceColour (0xff94a3b8));
        addAndMakeVisible (k.label);

        k.att = stdmake_uniquejuceAudioProcessorValueTreeStateSliderAttachment (proc.params, paramId, k.slider);
    }

    static void placeKnob (KnobUnit& k, juceRectangleint area)
    {
        k.label.setBounds (area.removeFromBottom (14));
        k.slider.setBounds (area);
    }

    static void placeKnobHorizontal (KnobUnit& k, juceRectangleint area)
    {
        k.slider.setBounds (area.removeFromLeft (54));
        k.label.setJustificationType (juceJustificationcentredLeft);
        k.label.setBounds (area.reduced (6, 0));
    }

    void timerCallback() override { repaint(); }

    MbudSpaceProcessor& proc;
    CockpitLookAndFeel cockpitLnf;
    CockpitViewport viewport;
    StereoMeter inMeter, outMeter;

    juceComboBox flowBox;
    stdunique_ptrjuceAudioProcessorValueTreeStateComboBoxAttachment flowAtt;

    juceTextButton autoGainBtn;
    stdunique_ptrjuceAudioProcessorValueTreeStateButtonAttachment autoGainAtt;

    KnobUnit harmonyKnob, satKnob, oddEvenKnob;
    KnobUnit cLowKnob, cMidKnob, cHighKnob;
    KnobUnit airKnob, airFreqKnob;
    KnobUnit wLowKnob, wMidKnob, wHighKnob;
    KnobUnit spDecayKnob, spPreKnob, spMixKnob;
    KnobUnit mixKnob, outKnob;
};

juceAudioProcessorEditor MbudSpaceProcessorcreateEditor()
{
    return new MbudSpaceEditor (this);
}

juceAudioProcessor JUCE_CALLTYPE createPluginFilter()
{
    return new MbudSpaceProcessor();
}
