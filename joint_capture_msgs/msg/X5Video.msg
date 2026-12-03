# One CameraSDK video callback. data is byte-for-byte original Annex B.
uint64 sequence
int64 sdk_timestamp_raw
int64 host_unix_ns
int64 host_monotonic_ns
uint8 stream_type
int32 stream_index
string codec
bool random_access
# Cached parameter sets for an independently decodable start. May be empty.
uint8[] decoder_config
uint8[] data
