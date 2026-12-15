// Included inside gpu_image_processor.cu's anonymous namespace.
struct LabPlane {
    unsigned char *data;
    size_t pitch;
    int width, height;
    __device__ float4 &at(int x,int y) const {
        return reinterpret_cast<float4 *>(data + size_t(y)*pitch)[x];
    }
};
__device__ float4 linearLab(float r,float g,float b) {
    float fx=labF((.4124564f*r+.3575761f*g+.1804375f*b)/.95047f);
    float fy=labF(.2126729f*r+.7151522f*g+.0721750f*b);
    float fz=labF((.0193339f*r+.1191920f*g+.9503041f*b)/1.08883f);
    return make_float4(116*fy-16,500*(fx-fy),200*(fy-fz),0);
}
__device__ float3 displayRgb(float4 p) {
    float f=(p.x+16)/116;
    float X=.95047f*labInv(f+p.y/500),Y=labInv(f),Z=1.08883f*labInv(f-p.z/200);
    return make_float3(gamma(clamp01(3.2404542f*X-1.5371385f*Y-.4985314f*Z)),
                       gamma(clamp01(-.969266f*X+1.8760108f*Y+.041556f*Z)),
                       gamma(clamp01(.0556434f*X-.2040259f*Y+1.0572252f*Z)));
}
__device__ float peak(float3 c){return fmaxf(c.x,fmaxf(c.y,c.z));}

template<int radius>
__device__ float4 bilateral(LabPlane image,int x,int y,float3 sigma,float space) {
    float4 c=image.at(x,y);
    float3 sums=make_float3(0,0,0),weights=make_float3(0,0,0);
    for(int j=-radius;j<=radius;++j)for(int i=-radius;i<=radius;++i){
        int d=i*i+j*j;
        if(d>radius*radius)continue;
        float4 p=image.at(min(image.width-1,max(0,x+i)),min(image.height-1,max(0,y+j)));
        float spatial=-.5f*d/(space*space);
        float dl=(p.x-c.x)/sigma.x,da=(p.y-c.y)/sigma.y,db=(p.z-c.z)/sigma.z;
        float wl=__expf(spatial-.5f*dl*dl),wa=__expf(spatial-.5f*da*da),wb=__expf(spatial-.5f*db*db);
        sums.x+=wl*p.x;sums.y+=wa*p.y;sums.z+=wb*p.z;
        weights.x+=wl;weights.y+=wa;weights.z+=wb;
    }
    return make_float4(sums.x/weights.x,sums.y/weights.y,sums.z/weights.z,0);
}
__global__ void filterAndCount(LabPlane src,LabPlane dst,float sigma,unsigned *hist) {
    __shared__ unsigned bins[256];
    int t=threadIdx.y*blockDim.x+threadIdx.x;
    bins[t]=0;__syncthreads();
    int x=blockIdx.x*blockDim.x+threadIdx.x,y=blockIdx.y*blockDim.y+threadIdx.y;
    if(x<src.width && y<src.height){
        float4 p=bilateral<3>(src,x,y,make_float3(.4f*sigma,sigma,sigma),1.5f);
        p.y*=1.125f;p.z*=1.125f;
        dst.at(x,y)=p;
        atomicAdd(&bins[byte(p.x*2.55f)],1);
    }
    __syncthreads();
    if(bins[t])atomicAdd(hist+t,bins[t]);
}
__global__ void pairIntensity(const unsigned *hist,int left,int right,float *factor){
    float m=0;
    for(int side=0;side<2;++side){
        int n=side?right:left;
        unsigned sum=0;
        for(int i=0;i<256;++i){
            sum+=hist[256*side+i];
            if(sum>=unsigned((n+1)/2)){m+=i/510.f;break;}
        }
    }
    *factor=fminf(3.8f,fmaxf(1.f,.36f*(1-m)/(.64f*fmaxf(m,1.e-6f))));
}
__global__ void liftShadow(LabPlane src,LabPlane dst,const float *factor){
    int x=blockIdx.x*blockDim.x+threadIdx.x,y=blockIdx.y*blockDim.y+threadIdx.y;
    if(x>=src.width||y>=src.height)return;
    float4 p=src.at(x,y);
    float weight=clamp01((.95f-peak(displayRgb(p)))/.4f);
    float total=0,sum=0;
    if(weight>0 && *factor>1){
        for(int j=-6;j<=6;++j)for(int i=-6;i<=6;++i){
            int d=i*i+j*j;if(d>36)continue;
            float l=src.at(min(src.width-1,max(0,x+i)),min(src.height-1,max(0,y+j))).x;
            float diff=l-p.x;
            float w=__expf(-d/18.f-diff*diff/12.5f);sum+=w*l;total+=w;
        }
        float b=sum/(100*total);
        p.x+=100*weight*weight*(3-2*weight)*((*factor)*b/(1+(*factor-1)*b)-b);
    }
    dst.at(x,y)=p;
}
struct ChromaFit {float aa,ab,ba,bb,a0,b0;};
__global__ void shadowDisplay(LabPlane base,LabPlane lifted,unsigned char *rgb,size_t pitch,
                              const float *factor,ChromaFit fit){
    int x=blockIdx.x*blockDim.x+threadIdx.x,y=blockIdx.y*blockDim.y+threadIdx.y;
    if(x>=base.width||y>=base.height)return;
    float4 p=lifted.at(x,y);
    float3 original=displayRgb(base.at(x,y));
    // The chart fit was evaluated only for dark pairs (factor above 2.9).
    float strength=clamp01((*factor-2.5f)/.4f);
    if(strength>0 && peak(original)<.95f){
        float4 smooth=bilateral<3>(lifted,x,y,make_float3(.65f,3,3),2);
        float da=(fit.aa-1)*smooth.y+fit.ba*smooth.z+fit.a0;
        float db=fit.ab*smooth.y+(fit.bb-1)*smooth.z+fit.b0;
        float limit=fminf(1.f,16/fmaxf(.001f,hypotf(da,db)));
        float w=strength*clamp01((90-p.x)/20)*clamp01(p.x/8);
        p.y+=w*(limit*da+.85f*(smooth.y-p.y));
        p.z+=w*(limit*db+.85f*(smooth.z-p.z));
        p.x+=strength*(smooth.x-p.x);
    }
    float3 v=displayRgb(p);
    auto *out=rgb+size_t(y)*pitch+3*x;
    float a[3]={original.x,original.y,original.z},b[3]={v.x,v.y,v.z};
    float blend=peak(original)>=.95f?0.f:1.f;
    for(int c=0;c<3;++c)if(b[c]>a[c])
        blend=fminf(blend,fmaxf(0.f,254.f/255-a[c])/(b[c]-a[c]));
    for(int c=0;c<3;++c)out[c]=byte(255*(a[c]+blend*(b[c]-a[c])));
}
