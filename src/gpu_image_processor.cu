#include "gpu_image_processor.hpp"
#include "bayer_format.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>
#include <mutex>

namespace passive_stereo_capture {
namespace {
void check(cudaError_t error) { if (error != cudaSuccess) throw std::runtime_error(cudaGetErrorString(error)); }
__device__ float clamp01(float x) { return fminf(1.f,fmaxf(0.f,x)); }
__device__ unsigned char byte(float x) { return static_cast<unsigned char>(fminf(255.f,fmaxf(0.f,x))+.5f); }
__device__ float gamma(float x){return x<=.0031308f?12.92f*x:1.055f*powf(x,1.f/2.4f)-.055f;}
struct Matrix { float v[9]; };
__device__ float sample(const unsigned char *raw,size_t pitch,int w,int h,int x,int y,int fmt,int bits) {
    // Reflect coordinates preserves CFA parity at the image borders.
    if(x<0)x=-x;if(y<0)y=-y;if(x>=w)x=2*w-2-x;if(y>=h)y=2*h-2-y;
    const auto *p=raw+size_t(y)*pitch; unsigned value;
    if(fmt==0)value=p[x];
    else if(fmt==1 || fmt==2) { // PFNC 10p/12p continuous little-endian bitstream.
        const int pos=x*bits, index=pos/8, shift=pos%8;
        value=(unsigned(p[index]) | (unsigned(p[index+1])<<8))>>shift;
        value&=(1u<<bits)-1;
    } else { // GigE Packed: high bytes, low-bit nibbles, high bytes.
        const int index=(x/2)*3, shift=bits-8;
        const unsigned mask=(1u<<shift)-1;
        value=(unsigned(p[index+(x%2 ? 2:0)])<<shift) |
            ((unsigned(p[index+1])>>(x%2 ? 4:0))&mask);
    }
    return float(value)/float((1u<<bits)-1);
}
__global__ void demosaic(const unsigned char *raw,size_t pitch,int w,int h,int fmt,int bits,
                         unsigned char *rgb,size_t out_pitch,Matrix ccm,bool output_srgb) {
    int x=blockIdx.x*blockDim.x+threadIdx.x,y=blockIdx.y*blockDim.y+threadIdx.y;
    if(x>=w||y>=h)return;
    float center=sample(raw,pitch,w,h,x,y,fmt,bits),r,g,b;
    float horizontal=.5f*(sample(raw,pitch,w,h,x-1,y,fmt,bits)+sample(raw,pitch,w,h,x+1,y,fmt,bits));
    float vertical=.5f*(sample(raw,pitch,w,h,x,y-1,fmt,bits)+sample(raw,pitch,w,h,x,y+1,fmt,bits));
    if(!(x&1)&&!(y&1)) {
        r=center;g=.5f*(horizontal+vertical);
        b=.25f*(sample(raw,pitch,w,h,x-1,y-1,fmt,bits)+sample(raw,pitch,w,h,x+1,y-1,fmt,bits)+
                 sample(raw,pitch,w,h,x-1,y+1,fmt,bits)+sample(raw,pitch,w,h,x+1,y+1,fmt,bits));
    } else if((x&1)&&(y&1)) {
        b=center;g=.5f*(horizontal+vertical);
        r=.25f*(sample(raw,pitch,w,h,x-1,y-1,fmt,bits)+sample(raw,pitch,w,h,x+1,y-1,fmt,bits)+
                 sample(raw,pitch,w,h,x-1,y+1,fmt,bits)+sample(raw,pitch,w,h,x+1,y+1,fmt,bits));
    } else {g=center;if(!(y&1)){r=horizontal;b=vertical;}else{r=vertical;b=horizontal;}}
    auto *out=rgb+size_t(y)*out_pitch+3*x;
    for(int c=0;c<3;++c) {
        float value=clamp01(ccm.v[3*c]*r+ccm.v[3*c+1]*g+ccm.v[3*c+2]*b);
        out[c]=byte(255.f*(output_srgb?gamma(value):value));
    }
}
__global__ void resizeRgb(const unsigned char *src,size_t src_pitch,int sw,int sh,
                           unsigned char *dst,size_t dst_pitch,int dw,int dh) {
    int x=blockIdx.x*blockDim.x+threadIdx.x,y=blockIdx.y*blockDim.y+threadIdx.y;
    if(x>=dw||y>=dh)return;
    float sx=fmaxf(0.f,(x+.5f)*sw/dw-.5f),sy=fmaxf(0.f,(y+.5f)*sh/dh-.5f);
    int x0=int(sx),y0=int(sy),x1=min(x0+1,sw-1),y1=min(y0+1,sh-1);
    float fx=sx-x0,fy=sy-y0;
    for(int c=0;c<3;++c){float top=src[size_t(y0)*src_pitch+3*x0+c]*(1-fx)+src[size_t(y0)*src_pitch+3*x1+c]*fx;
      float bottom=src[size_t(y1)*src_pitch+3*x0+c]*(1-fx)+src[size_t(y1)*src_pitch+3*x1+c]*fx;
      dst[size_t(y)*dst_pitch+3*x+c]=byte(top*(1-fy)+bottom*fy);}
}
__global__ void rgbToGray(const unsigned char *rgb, size_t pitch, int w, int h,
                          unsigned char *gray, size_t gray_pitch) {
    int x=blockIdx.x*blockDim.x+threadIdx.x, y=blockIdx.y*blockDim.y+threadIdx.y;
    if(x>=w || y>=h)return;
    const auto *p=rgb+size_t(y)*pitch+3*x;
    gray[size_t(y)*gray_pitch+x]=byte(.299f*p[0]+.587f*p[1]+.114f*p[2]);
}
__device__ float linear(float x){return x<=.04045f?x/12.92f:powf((x+.055f)/1.055f,2.4f);}
__device__ float labF(float x){return x>.0088564517f?cbrtf(x):7.787037f*x+16.f/116.f;}
__device__ float labInv(float x){float cube=x*x*x;return cube>.0088564517f?cube:(x-16.f/116.f)/7.787037f;}
__global__ void toLab(const unsigned char *rgb,size_t pitch,int w,int h,float4 *lab) {
    int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=w*h)return;
    const auto *p=rgb+size_t(i/w)*pitch+(i%w)*3;
    float r=linear(p[0]/255.f),g=linear(p[1]/255.f),b=linear(p[2]/255.f);
    float fx=labF((.4124564f*r+.3575761f*g+.1804375f*b)/.95047f);
    float fy=labF(.2126729f*r+.7151522f*g+.0721750f*b);
    float fz=labF((.0193339f*r+.1191920f*g+.9503041f*b)/1.08883f);
    lab[i]=make_float4((116*fy-16)*2.55f,500*(fx-fy),200*(fy-fz),0);
}
__global__ void makeLut(const float4 *lab,int w,int h,int tiles,float clip,unsigned char *lut) {
    int tile=blockIdx.x,tx=tile%tiles,ty=tile/tiles;
    int x0=tx*w/tiles,x1=(tx+1)*w/tiles,y0=ty*h/tiles,y1=(ty+1)*h/tiles;
    int count=(x1-x0)*(y1-y0);
    __shared__ unsigned hist[256];int t=threadIdx.x;hist[t]=0;__syncthreads();
    for(int i=t;i<count;i+=256){int x=x0+i%(x1-x0),y=y0+i/(x1-x0);atomicAdd(&hist[byte(lab[y*w+x].x)],1);}
    __syncthreads();
    // CDF construction per tile is tiny; one thread avoids cross-block state.
    if(t==0){unsigned limit=max(1,int(clip*count/256)),excess=0;
      for(int b=0;b<256;++b){if(hist[b]>limit){excess+=hist[b]-limit;hist[b]=limit;}}
      unsigned batch=excess/256,residual=excess%256;int step=max(1,int(256/max(1u,residual)));
      for(int b=0;b<256;++b)hist[b]+=batch;
      for(int b=0;residual && b<256;b+=step,--residual)++hist[b];
      unsigned cdf=0;for(int b=0;b<256;++b){cdf+=hist[b];lut[tile*256+b]=byte(cdf*255.f/count);}
    }
}
__global__ void applyLut(unsigned char *rgb,size_t pitch,int w,int h,int tiles,const float4 *lab,const unsigned char *lut) {
    int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=w*h)return;int x=i%w,y=i/w;
    float tx=(x+.5f)*tiles/w-.5f,ty=(y+.5f)*tiles/h-.5f;int ix=int(floorf(tx)),iy=int(floorf(ty));
    float fx=tx-ix,fy=ty-iy;int x0=max(0,ix),x1=min(tiles-1,ix+1),y0=max(0,iy),y1=min(tiles-1,iy+1);
    x0=min(tiles-1,x0);y0=min(tiles-1,y0);x1=max(0,x1);y1=max(0,y1);
    float4 p=lab[i];int bin=byte(p.x);
    float top=lut[(y0*tiles+x0)*256+bin]*(1-fx)+lut[(y0*tiles+x1)*256+bin]*fx;
    float bottom=lut[(y1*tiles+x0)*256+bin]*(1-fx)+lut[(y1*tiles+x1)*256+bin]*fx;
    float l=(top*(1-fy)+bottom*fy)/2.55f,fyLab=(l+16)/116.f;
    float X=.95047f*labInv(fyLab+p.y/500),Y=labInv(fyLab),Z=1.08883f*labInv(fyLab-p.z/200);
    auto *out=rgb+size_t(y)*pitch+3*x;
    out[0]=byte(255*gamma(clamp01(3.2404542f*X-1.5371385f*Y-.4985314f*Z)));
    out[1]=byte(255*gamma(clamp01(-.969266f*X+1.8760108f*Y+.041556f*Z)));
    out[2]=byte(255*gamma(clamp01(.0556434f*X-.2040259f*Y+1.0572252f*Z)));
}
}
DeviceImage::DeviceImage(int w,int h,int c):width(w),height(h),channels(c){
    if(w<=0||h<=0||c<=0)throw std::invalid_argument("Invalid device image geometry");
    check(cudaMallocPitch(reinterpret_cast<void**>(&data),&pitch,size_t(w)*c,h));
}
DeviceImage::~DeviceImage(){if(data)cudaFree(data);}
GpuStereoFrame::GpuStereoFrame(){check(cudaEventCreateWithFlags(&ready,cudaEventDisableTiming));}
GpuStereoFrame::~GpuStereoFrame(){if(ready){cudaEventSynchronize(ready);cudaEventDestroy(ready);}}
// Recycle device storage only after the last consumer releases its frame.
// cudaMalloc/cudaFree may fence other CUDA streams; keep them off the frame path.
struct DeviceImagePool : std::enable_shared_from_this<DeviceImagePool> {
    std::mutex mutex;
    std::vector<std::unique_ptr<DeviceImage>> available;
    std::shared_ptr<DeviceImage> acquire(int w, int h, int c) {
        std::unique_ptr<DeviceImage> result;
        {
            std::lock_guard<std::mutex> lock(mutex);
            for (auto it=available.begin(); it!=available.end(); ++it) {
                if ((*it)->width==w && (*it)->height==h && (*it)->channels==c) {
                    result=std::move(*it); available.erase(it); break;
                }
            }
        }
        if (!result) result=std::make_unique<DeviceImage>(w,h,c);
        auto pool=shared_from_this();
        return std::shared_ptr<DeviceImage>(result.release(), [pool](DeviceImage *image) {
            std::lock_guard<std::mutex> lock(pool->mutex);
            pool->available.emplace_back(image);
        });
    }
};
struct GpuImageProcessor::Impl {
    std::shared_ptr<DeviceImagePool> pool{std::make_shared<DeviceImagePool>()};
    GpuProcessingConfig config;cudaStream_t stream{};float4 *lab{nullptr};unsigned char *lut{nullptr};size_t capacity{0};
    explicit Impl(const GpuProcessingConfig &c):config(c){
        if(!std::isfinite(c.clahe_clip)||c.clahe_clip<=0||c.clahe_tiles<1||c.clahe_tiles>64 ||
           c.preview_width<=0||c.preview_height<=0 || c.depth_width<0 || c.depth_height<0 ||
           ((c.depth_width==0)!=(c.depth_height==0)))throw std::invalid_argument("Invalid GPU processing configuration");
        for(int i=0;i<9;++i)if(!std::isfinite(c.ccm_left.val[i])||!std::isfinite(c.ccm_right.val[i]))
            throw std::invalid_argument("Nonfinite GPU color matrix");
        check(cudaStreamCreateWithFlags(&stream,cudaStreamNonBlocking));
    }
    ~Impl(){cudaStreamSynchronize(stream);if(lab)cudaFree(lab);if(lut)cudaFree(lut);cudaStreamDestroy(stream);}
    void enhance(const std::shared_ptr<DeviceImage>&image){
        if(!config.clahe)return;
        size_t size=size_t(image->width)*image->height;
        if(size>capacity){if(lab)check(cudaFree(lab));lab=nullptr;capacity=0;check(cudaMalloc(reinterpret_cast<void**>(&lab),size*sizeof(float4)));capacity=size;}
        int tiles=std::min(config.clahe_tiles,std::min(image->width,image->height));
        if(!lut)check(cudaMalloc(reinterpret_cast<void**>(&lut),64*64*256));
        toLab<<<(size+255)/256,256,0,stream>>>(image->data,image->pitch,image->width,image->height,lab);
        makeLut<<<tiles*tiles,256,0,stream>>>(lab,image->width,image->height,tiles,config.clahe_clip,lut);
        applyLut<<<(size+255)/256,256,0,stream>>>(image->data,image->pitch,image->width,image->height,tiles,lab,lut);
        check(cudaGetLastError());
    }
    std::shared_ptr<DeviceImage> scaled(const std::shared_ptr<DeviceImage>&src,int w,int h,bool enhance_image){
        if(w==src->width&&h==src->height&&!enhance_image)return src;
        auto out=pool->acquire(w,h,3);dim3 block(16,16),grid((w+15)/16,(h+15)/16);
        resizeRgb<<<grid,block,0,stream>>>(src->data,src->pitch,src->width,src->height,out->data,out->pitch,w,h);
        check(cudaGetLastError());if(enhance_image)enhance(out);return out;
    }
};
GpuImageProcessor::GpuImageProcessor(const GpuProcessingConfig&c):impl_(std::make_unique<Impl>(c)){}
GpuImageProcessor::~GpuImageProcessor()=default;
std::shared_ptr<GpuStereoFrame> GpuImageProcessor::process(const cv::Mat&left,const FrameMetadata&lm,
        const cv::Mat&right,const FrameMetadata&rm,bool depth,bool preview,bool slam){
    auto out=std::make_shared<GpuStereoFrame>();out->host_left_owner=left;out->host_right_owner=right;
    // Local device storage is kept until all producer kernels finish, including on exceptions.
    std::vector<std::shared_ptr<DeviceImage>> temporaries;
    try {
        const cv::Mat inputs[2]={left,right};const FrameMetadata *metadata[2]={&lm,&rm};
        for(int side=0;side<2;++side){
            const auto &meta=*metadata[side];auto f=bayerFormat(meta.at("pixel_format"));
            int w=std::stoi(meta.at("width")),h=std::stoi(meta.at("height"));
            if(w<2||h<2||inputs[side].type()!=CV_8UC1||inputs[side].rows!=h||size_t(inputs[side].cols)!=f.rowBytes(w))
                throw std::invalid_argument("GPU Bayer geometry mismatch");
            auto raw=impl_->pool->acquire(inputs[side].cols,h,1);temporaries.push_back(raw);
            check(cudaMemcpy2DAsync(raw->data,raw->pitch,inputs[side].data,inputs[side].step,
                                   inputs[side].cols,h,cudaMemcpyHostToDevice,impl_->stream));
            auto rgb=impl_->pool->acquire(w,h,3);temporaries.push_back(rgb);
            int fmt=f.name=="BayerRG8"?0:f.name=="BayerRG10p"?1:f.name=="BayerRG12p"?2:3;
            Matrix matrix;auto m=impl_->config.color_correction?(side?impl_->config.ccm_right:impl_->config.ccm_left):cv::Matx33f::eye();
            std::copy(m.val,m.val+9,matrix.v);dim3 block(16,16),grid((w+15)/16,(h+15)/16);
            demosaic<<<grid,block,0,impl_->stream>>>(raw->data,raw->pitch,w,h,fmt,f.bits,rgb->data,rgb->pitch,matrix,impl_->config.output_srgb);check(cudaGetLastError());
            if(slam){
                auto gray=impl_->pool->acquire(w,h,1);
                rgbToGray<<<grid,block,0,impl_->stream>>>(rgb->data,rgb->pitch,w,h,gray->data,gray->pitch);
                check(cudaGetLastError());
                if(side)out->slam_right=gray;else out->slam_left=gray;
            }
            if(depth){int dw=impl_->config.depth_width?impl_->config.depth_width:w,dh=impl_->config.depth_height?impl_->config.depth_height:h;
                auto image=impl_->scaled(rgb,dw,dh,impl_->config.clahe);if(side)out->right=image;else out->left=image;}
            if(preview){auto image=impl_->scaled(rgb,impl_->config.preview_width,impl_->config.preview_height,impl_->config.clahe);
                if(side)out->preview_right=image;else out->preview_left=image;}
        }
        check(cudaEventRecord(out->ready,impl_->stream));
        // cudaFree of temporary uploads would serialize each pair. Retain them in
        // the shared frame using aliasing ownership until its producer event completes.
        struct Storage { std::vector<std::shared_ptr<DeviceImage>> images;std::shared_ptr<GpuStereoFrame> frame; };
        auto storage=std::make_shared<Storage>();storage->images=std::move(temporaries);storage->frame=out;
        return std::shared_ptr<GpuStereoFrame>(storage,out.get());
    } catch(...){cudaStreamSynchronize(impl_->stream);throw;}
}
void downloadGpuImage(const DeviceImage &image,cudaEvent_t ready,cv::Mat&rgb,cudaStream_t stream){
    if(image.channels!=1 && image.channels!=3)throw std::invalid_argument("Unsupported download channels");
    check(cudaStreamWaitEvent(stream,ready,0));rgb.create(image.height,image.width,CV_MAKETYPE(CV_8U,image.channels));
    check(cudaMemcpy2DAsync(rgb.data,rgb.step,image.data,image.pitch,size_t(image.width)*image.channels,image.height,cudaMemcpyDeviceToHost,stream));
    check(cudaStreamSynchronize(stream));
}
}
