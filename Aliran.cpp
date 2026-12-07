#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_dsp/juce_dsp.h>

class AliranProcessor : public juce::AudioProcessor
{
public:
    AliranProcessor()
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
        // Isi koefisien sebelum prepare supaya tidak ada alokasi memori di thread audio
        *shelf.state = juce::dsp::IIR::ArrayCoefficients<float>::makeHighShelf (
            sr, juce::jmin (10000.0f, (float) sr * 0.45f), 0.707f,
            juce::Decibels::decibelsToGain (get ("air")));
        shelf.prepare (spec);
        outGain.prepare (spec);
        outGain.setRampDurationSeconds (0.02);

        colorSmooth.reset (sr * (double) oversampling.getOversamplingFactor(), 0.02);
        widthSmooth.reset (sr, 0.02);
        airSmooth.reset (sr, 0.02);
        colorSmooth.setCurrentAndTargetValue (get ("color") / 100.0f);
        widthSmooth.setCurrentAndTargetValue (get ("width") / 100.0f);
        airSmooth.setCurrentAndTargetValue (get ("air"));

        sideLow = 0.0f;
        sideCoeff = 1.0f - std::exp (-juce::MathConstants<float>::twoPi * 150.0f / (float) sr);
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

        // Potong jadi beberapa bagian kalau host mengirim blok lebih besar
        for (size_t start = 0; start < full.getNumSamples(); start += (size_t) maxBlock)
        {
            const auto length = juce::jmin ((size_t) maxBlock, full.getNumSamples() - start);
            processChunk (full.getSubBlock (start, length));
        }
    }

    juce::AudioProcessorEditor* createEditor() override
    {
        return new juce::GenericAudioProcessorEditor (*this);
    }

    bool hasEditor() const override                       { return true; }
    const juce::String getName() const override           { return "Aliran"; }
    bool acceptsMidi() const override                     { return false; }
    bool producesMidi() const override                    { return false; }
    double getTailLengthSeconds() const override          { return 0.0; }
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

private:
    static juce::AudioProcessorValueTreeState::ParameterLayout createLayout()
    {
        juce::AudioProcessorValueTreeState::ParameterLayout layout;

        auto add = [&layout] (const char* id, const char* name, float lo, float hi, float def)
        {
            layout.add (std::make_unique<juce::AudioParameterFloat> (
                juce::ParameterID { id, 1 }, name,
                juce::NormalisableRange<float> (lo, hi, 0.1f), def));
        };

        add ("color",  "Color (%)",   0.0f,   100.0f, 20.0f);
        add ("air",    "Air (dB)",    0.0f,   9.0f,   2.0f);
        add ("width",  "Width (%)",   0.0f,   200.0f, 100.0f);
        add ("mix",    "Mix (%)",     0.0f,   100.0f, 100.0f);
        add ("output", "Output (dB)", -12.0f, 12.0f,  0.0f);
        return layout;
    }

    float get (const char* id) const { return params.getRawParameterValue (id)->load(); }

    void processChunk (juce::dsp::AudioBlock<float> block)
    {
        mixer.setWetMixProportion (get ("mix") / 100.0f);
        mixer.pushDrySamples (block);

        // 1. Color: saturasi lembut dengan oversampling
        colorSmooth.setTargetValue (get ("color") / 100.0f);
        auto up = oversampling.processSamplesUp (block);

        for (size_t i = 0; i < up.getNumSamples(); ++i)
        {
            const float amount = colorSmooth.getNextValue();
            const float drive = 1.0f + 5.0f * amount;

            for (size_t ch = 0; ch < up.getNumChannels(); ++ch)
            {
                auto* d = up.getChannelPointer (ch);
                const float wet = std::tanh (drive * d[i]) / std::sqrt (drive);
                d[i] += amount * (wet - d[i]);
            }
        }

        oversampling.processSamplesDown (block);

        // 2. Air: high shelf
        airSmooth.setTargetValue (get ("air"));
        const float airDb = airSmooth.skip ((int) block.getNumSamples());
        *shelf.state = juce::dsp::IIR::ArrayCoefficients<float>::makeHighShelf (
            sr, juce::jmin (10000.0f, (float) sr * 0.45f), 0.707f,
            juce::Decibels::decibelsToGain (airDb));
        shelf.process (juce::dsp::ProcessContextReplacing<float> (block));

        // 3. Width: mid/side, bass di bawah sekitar 150 Hz tidak dilebarkan
        widthSmooth.setTargetValue (get ("width") / 100.0f);
        auto* left  = block.getChannelPointer (0);
        auto* right = block.getChannelPointer (1);

        for (size_t i = 0; i < block.getNumSamples(); ++i)
        {
            const float width = widthSmooth.getNextValue();
            const float mid  = 0.5f * (left[i] + right[i]);
            float side       = 0.5f * (left[i] - right[i]);

            sideLow += sideCoeff * (side - sideLow);
            side = sideLow + width * (side - sideLow);

            left[i]  = mid + side;
            right[i] = mid - side;
        }

        mixer.mixWetSamples (block);

        outGain.setGainDecibels (get ("output"));
        outGain.process (juce::dsp::ProcessContextReplacing<float> (block));
    }

    juce::AudioProcessorValueTreeState params;

    juce::dsp::Oversampling<float> oversampling {
        2, 2, juce::dsp::Oversampling<float>::filterHalfBandPolyphaseIIR, true, true };
    juce::dsp::DryWetMixer<float> mixer { 512 };
    juce::dsp::ProcessorDuplicator<juce::dsp::IIR::Filter<float>,
                                   juce::dsp::IIR::Coefficients<float>> shelf;
    juce::dsp::Gain<float> outGain;
    juce::SmoothedValue<float> colorSmooth, widthSmooth, airSmooth;

    double sr = 44100.0;
    int maxBlock = 512;
    float sideLow = 0.0f, sideCoeff = 0.0f;
};

juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter()
{
    return new AliranProcessor();
}
