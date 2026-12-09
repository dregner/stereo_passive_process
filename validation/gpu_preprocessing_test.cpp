#include "gpu_image_processor.hpp"
#include "bayer_format.hpp"
#include <opencv2/imgproc.hpp>
#include <iostream>
#include <vector>
#include <cmath>
using namespace passive_stereo_capture;
void require(bool v,const char*m){if(!v)throw std::runtime_error(m);}
cv::Mat input(const BayerFormat&f,int w,int h){
    cv::Mat raw(h,f.rowBytes(w),CV_8UC1,cv::Scalar(0));
    for(int y=0;y<h;++y){auto *row=raw.ptr<uint8_t>(y);std::vector<unsigned> values(w);
        for(int x=0;x<w;++x){unsigned value=y%2?(x%2?30:100):(x%2?100:220);values[x]=(value<<(f.bits-8))|((1u<<(f.bits-8))-1);}
        if(f.bits==8){for(int x=0;x<w;++x)row[x]=values[x];}
        else if(f.name.find("Packed")!=std::string::npos){unsigned shift=f.bits-8,mask=(1u<<shift)-1;
            for(int x=0;x<w;x+=2){row[x/2*3]=values[x]>>shift;row[x/2*3+1]=(values[x]&mask)|((values[x+1]&mask)<<4);row[x/2*3+2]=values[x+1]>>shift;}}
        else for(int x=0;x<w;++x)for(unsigned b=0;b<f.bits;++b){unsigned i=x*f.bits+b;row[i/8]|=((values[x]>>b)&1)<<(i%8);}
    }return raw;
}
int main(){int count=0;auto error=cudaGetDeviceCount(&count);if(error!=cudaSuccess||count==0){std::cout<<"SKIP: CUDA device unavailable: "<<cudaGetErrorString(error)<<'\n';return 77;}
    cudaStream_t consumer=nullptr;
    try{
        if(cudaStreamCreateWithFlags(&consumer,cudaStreamNonBlocking)!=cudaSuccess)throw std::runtime_error("Cannot create test consumer stream");
        for(const auto&name:{"BayerRG8","BayerRG10p","BayerRG12p","BayerRG10Packed","BayerRG12Packed"}){
            auto f=bayerFormat(name);auto raw=input(f,32,24),original=raw.clone();
            FrameMetadata meta{{"pixel_format",name},{"width","32"},{"height","24"}};
            GpuProcessingConfig config;config.color_correction=true;
            config.ccm_left=cv::Matx33f(1.1f,0,0,0,.9f,0,0,0,1.2f);
            config.ccm_right=cv::Matx33f(.8f,0,0,0,1.1f,0,0,0,1.f);
            config.depth_width=16;config.depth_height=12;config.preview_width=8;config.preview_height=6;
            GpuImageProcessor processor(config);auto frame=processor.process(raw,meta,raw,meta,true,true);
            cv::Mat image;downloadGpuImage(*frame->left,frame->ready,image,consumer);
            require(image.size()==cv::Size(16,12),"GPU depth resize failed");
            const auto mean=cv::mean(image);
            require(std::abs(mean[0]-242)<=2&&std::abs(mean[1]-90)<=2&&std::abs(mean[2]-36)<=2,"GPU unpack/CFA/RGB/CCM mismatch");
            downloadGpuImage(*frame->preview_right,frame->ready,image,consumer);
            require(image.size()==cv::Size(8,6),"GPU preview resize failed");
            const auto right_mean=cv::mean(image);
            require(std::abs(right_mean[0]-176)<=2&&std::abs(right_mean[1]-110)<=2&&std::abs(right_mean[2]-30)<=2,
                    "Left/right GPU color matrices were mixed");
            require(cv::norm(raw,original,cv::NORM_INF)==0,"Raw snapshot pixels modified");
            if (f.bits>8) {
                // Low sensor bits must survive until CCM: early conversion to 8-bit
                // would turn these samples into zero before the gain is applied.
                cv::Mat low(raw.size(),raw.type(),cv::Scalar(0));
                const unsigned v=f.bits==10?1:7;
                for(int y=0;y<low.rows;++y){auto *row=low.ptr<uint8_t>(y);
                    if(f.name.find("Packed")!=std::string::npos){unsigned shift=f.bits-8,mask=(1u<<shift)-1;
                        for(int x=0;x<32;x+=2){row[x/2*3]=v>>shift;row[x/2*3+1]=(v&mask)|((v&mask)<<4);row[x/2*3+2]=v>>shift;}}
                    else for(int x=0;x<32;++x)for(unsigned bit=0;bit<f.bits;++bit){unsigned i=x*f.bits+bit;row[i/8]|=((v>>bit)&1)<<(i%8);}
                }
                auto boost=config;boost.ccm_left=boost.ccm_right=cv::Matx33f::eye()*64.f;
                GpuImageProcessor precise(boost);auto low_frame=precise.process(low,meta,low,meta,true,false);
                downloadGpuImage(*low_frame->left,low_frame->ready,image,consumer);
                const auto value=cv::mean(image);const auto expected=v*255.f*64.f/((1u<<f.bits)-1);
                require(std::abs(value[0]-expected)<1&&std::abs(value[1]-expected)<1&&std::abs(value[2]-expected)<1,
                        "Packed low sensor bits lost before color correction");
            }
            // Dropped frames must drain their producer event before host/device owners die.
            auto dropped=processor.process(raw,meta,raw,meta,true,true);raw.release();dropped.reset();
        }
        GpuProcessingConfig c;c.clahe=true;c.preview_width=32;c.preview_height=32;c.clahe_tiles=8;
        GpuImageProcessor tone(c);cv::Mat gradient(32,32,CV_8UC1);
        for(int y=0;y<32;++y)for(int x=0;x<32;++x)gradient.at<uint8_t>(y,x)=40+x*3;
        FrameMetadata m{{"pixel_format","BayerRG8"},{"width","32"},{"height","32"}};
        auto frame=tone.process(gradient,m,gradient,m,false,true);cv::Mat rgb;
        downloadGpuImage(*frame->preview_left,frame->ready,rgb,consumer);
        require(rgb.type()==CV_8UC3,"CLAHE produced incorrect storage type");
        // Linear gray Bayer ramp is neutral only away from the reflected CFA border.
        for(int y=2;y<rgb.rows-2;++y)for(int x=2;x<rgb.cols-2;++x){auto p=rgb.at<cv::Vec3b>(y,x);
            require(std::abs(int(p[0])-p[1])<=2&&std::abs(int(p[1])-p[2])<=2,"CLAHE changed gray chromaticity");}
        require(cudaDeviceSynchronize()==cudaSuccess,"Asynchronous CUDA failure");
        cudaStreamDestroy(consumer);std::cout<<"GPU packing/CCM/resize/CLAHE/lifetime: PASS\n";return 0;
    }catch(const std::exception&e){if(consumer)cudaStreamDestroy(consumer);std::cerr<<e.what()<<'\n';return 1;}}
