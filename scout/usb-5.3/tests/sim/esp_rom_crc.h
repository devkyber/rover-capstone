#pragma once
inline uint32_t esp_rom_crc32_le(uint32_t initial,const uint8_t* p,size_t size){
  uint32_t c=~initial;
  while(size--){
    c^=*p++;
    for(int i=0;i<8;++i)c=(c>>1)^(0xedb88320u & -(c&1u));
  }
  return ~c;
}
