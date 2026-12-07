cmake_minimum_required(VERSION 3.22)
project(Aliran VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(FetchContent)
FetchContent_Declare(JUCE
    GIT_REPOSITORY https://github.com/juce-framework/JUCE.git
    GIT_TAG 8.0.12
    GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(JUCE)

juce_add_plugin(Aliran
    PRODUCT_NAME "Aliran"
    COMPANY_NAME "MyStudio"
    PLUGIN_MANUFACTURER_CODE Msto
    PLUGIN_CODE Alr1
    FORMATS VST3
    VST3_CATEGORIES Fx)

target_sources(Aliran PRIVATE Aliran.cpp)

target_compile_definitions(Aliran PUBLIC
    JUCE_WEB_BROWSER=0
    JUCE_USE_CURL=0
    JUCE_VST3_CAN_REPLACE_VST2=0)

target_link_libraries(Aliran
    PRIVATE
        juce::juce_audio_utils
        juce::juce_dsp
    PUBLIC
        juce::juce_recommended_config_flags
        juce::juce_recommended_warning_flags)
