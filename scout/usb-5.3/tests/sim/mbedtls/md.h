#pragma once
// Host-only HMAC adapter. The ESP build links against its bundled mbedTLS.
#ifdef __APPLE__
#include <CommonCrypto/CommonHMAC.h>
#else
#include <openssl/hmac.h>
#endif
constexpr int MBEDTLS_MD_SHA256=256;
const int *mbedtls_md_info_from_type(int){ return &MBEDTLS_MD_SHA256; }
int mbedtls_md_hmac(const int*,const uint8_t* key,size_t n,const uint8_t* msg,size_t m,uint8_t *out){
#ifdef __APPLE__
  CCHmac(kCCHmacAlgSHA256,key,n,msg,m,out);
  return 0;
#else
  unsigned int bytes=0;
  return HMAC(EVP_sha256(),key,int(n),msg,m,out,&bytes) && bytes==32 ? 0:-1;
#endif
}
