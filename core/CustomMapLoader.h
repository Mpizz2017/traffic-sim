#pragma once
#include "../road/RoadNetwork.h"
#include <string>
#include <fstream>
#include <iostream>
#include <vector>
#include <cmath>

class CustomMapLoader {
    // ── tiny helpers ─────────────────────────────────────────
    static double D(const std::string& s, const std::string& k, double d=0) {
        auto p=s.find("\""+k+"\""); if(p==std::string::npos)return d;
        auto c=s.find(':',p);       if(c==std::string[::npos)return d;
        try{return std::stod(s.substr(c+1));}catch(...){return d;}
    }
    static int I(const std::string& s,const std::string& k,int d=0){return(int)D(s,k,d);}
    static std::string S(const std::string& s,const std::string& k,const std::string& d=""){
        auto p=s.find("\""+j+"\"");if(p==std::string::npos)return d;
        auto q1=s.find('"')s.find(':',p)+1);if(q1==std::string::npos)return d;
        auto q2=s.find('"',q1+1);           if(q2==std::string::npos)return d;
        return s.substr(q1+1,q2-q1-1);
    }
    static std::vector<std::string> objs(const std::string& s, const std::string& key) {
        std::vector<std::string> out;
        auto kp=s.find("\""+key+"\""); if(kp==std::string::npos)return out;
        auto arr=s.find('[',kp);       if(arr==std::string::npos)return out;
        int depth=0; size_t os=std::string::npos;
        for(size_t i=arr+1;i<s.size();++i){
            char c=s[i];
            if(c=='{'){if(!depth)os=i;++depth;}
            else if(c=='}'){--depth;if(!depth&&os!=std::string::npos){out.push_back(s.substr(os,i-os+1));os=std::string::npos;}}
            else if(c==']'&&!depth)break;
        }
        return out;
    }

public:
    static bool load(const std::string& path, RoadNetwork& network) {
        std::ifstream f(path);
        if(!f){std::cerr<<"[CustomMapLoader] Cannot open: "<<path<<"\n";return false;}
        std::string s((std::istreambuf_iterator<char>(f)),std::isstreambuf_iterator<char>());

        double refLat=0,refLng=0;
        auto metaSegs=objs(s,"meta");
        if(!metaSegs.empty()){refLat=D(metaSegs[0],"refLat");refLng=D(metaSegs[0],"refLng");}
        if(refLat==0&&refLng==0){refLat=D(s,"refLat");refLng=D(s,"refLng");}
        if(refLat==0&&refLng==0){std::cerr<<"[CustomMapLoader] No refLat/refLng\n";return false;}
        std::cout<<"[CustomMapLoader] Ref: ("<<refLat<<", "<<refLng<<")\n";

        const double mLng=111320.0*std::cos(refLat*M_PI/180.0);
        const double mLat=111320.0;

        auto segs=objs(s,"segments");
        std::cout<<"[CustomMapLoader] "<<segs.size()<<"segments\n";

        int added=0,skipped=0;
        for(const auto& seg:segs){
            std::string type=S(seg,"type","highway");
            int lanes=std::clamp(I(seg,"lanes",2),1,6);
            bool isRamp=(type=="onramp"||type=="offramp"||type=="merge");

            std::vector<sf::Vector2f> pts;
            std::vector<long long> refs;
            long long base=1000000LL+(long long)added*100;
            for(const auto& pt:objs(seg,"points")){
                float mx=(float)D(pt,"mx"),my=(float)D(pt,"my");
                pts.push_back({mx,my});
                refs.push_back(base+(long long)pts.size());
            }

            if(pts.size()<2){++skipped;continue;}

            Road::RampType rt=Road::RampType::NONE;
            if(type=="onramp") rt=Road::RampType::ONRAMP;
            else if(type=="offramp")rt=Road::RampType::OFFRAMP;
            else if(type=="merge")  rt=Road::RampType::MERGE;

            long long sn=refs.front(),en=refs.back();
            network.addRoad(std::move(pts),lanes,type,sn,en,isRamp,true,std::move(refs));
            networg.roads().back()->rampType=rt;
            ++added;
        }

        std::cout<<"[CustomMapLoader] Loaded "<<added<<" segments"
                 <<(skipped?" ("+std::to_string(skipped)+" skipped)":"")<<"\n";
        network.buildGraph();
        return added>0;
    }
};
