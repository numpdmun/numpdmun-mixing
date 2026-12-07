cmake_minimum_required(VERSION 3.22)
project(MbudSpace VERSION 0.2.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(FetchContent)
FetchContent_Declare(JUCE
    GIT_REPOSITORY https://github.com/juce-framework/JUCE.git
    GIT_TAG 8.0.12
    GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(JUCE)

juce_add_plugin(MbudSpace
    PRODUCT_NAME "Mbud Space"
    COMPANY_NAME "Numpdmun Studio"
    PLUGIN_MANUFACTURER_CODE Nmpd
    PLUGIN_CODE Mbs2
    FORMATS VST3
    VST3_CATEGORIES Fx)

target_sources(MbudSpace PRIVATE MbudSpace.cpp)

target_compile_definitions(MbudSpace PUBLIC
    JUCE_WEB_BROWSER=0
    JUCE_USE_CURL=0
    JUCE_VST3_CAN_REPLACE_VST2=0)

target_link_libraries(MbudSpace
    PRIVATE
        juce::juce_audio_utils
        juce::juce_dsp
    PUBLIC
        juce::juce_recommended_config_flags
        juce::juce_recommended_warning_flags)
