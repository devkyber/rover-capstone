#pragma once
#include <map>
struct Preferences {
  static inline bool eraseOK=true;
  static inline std::map<std::string,std::string> data;
  std::string ns;
  bool begin(const char* name,bool){ns=std::string(name)+"/";return true;}
  bool isKey(const char* name){return data.count(ns+name);}
  bool remove(const char* name){return eraseOK && data.erase(ns+name);}
  size_t getBytesLength(const char* name){return isKey(name)?data.at(ns+name).size():0;}
  size_t getBytes(const char* name,void* dst,size_t len){
    if(!isKey(name) || getBytesLength(name)>len)return 0;
    auto &v=data.at(ns+name);
    memcpy(dst,v.data(),v.size());return v.size();
  }
  size_t putBytes(const char* name,const void* src,size_t n){
    data[ns+name]=std::string((const char*)src,n);return n;
  }
};
