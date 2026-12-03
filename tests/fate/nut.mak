# Opus is muxed with its NUT tag 'Opus', not the WAV twocc 0x704F,
# which demuxers older than that twocc cannot read
FATE_NUT_FFMPEG_FFPROBE-$(call REMUX, NUT, OGG_DEMUXER) += fate-nut-opus-remux
fate-nut-opus-remux: CMD = transcode ogg $(TARGET_SAMPLES)/ogg/intro-partial.opus nut "-c copy" "-c copy" "-show_entries stream=codec_name,codec_tag_string"

# Files muxed with the WAV twocc still demux as Opus
FATE_NUT_FFMPEG_FFPROBE-$(call REMUX, NUT, OGG_DEMUXER) += fate-nut-opus-twocc-remux
fate-nut-opus-twocc-remux: CMD = transcode ogg $(TARGET_SAMPLES)/ogg/intro-partial.opus nut "-c copy -tag:a 0x704F" "-c copy" "-show_entries stream=codec_name,codec_tag_string"

FATE_SAMPLES_FFMPEG_FFPROBE += $(FATE_NUT_FFMPEG_FFPROBE-yes)
fate-nut: $(FATE_NUT_FFMPEG_FFPROBE-yes)
