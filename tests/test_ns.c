#include <stdio.h>
#include <assert.h>
#include <time.h>
#include "../userspace/audio/mic_ns.h"
#define N (48000*6)
static int16_t in[N],out[N],alt[N];
int main(void){
	unsigned seed=14;
	ns_begin();
	for(int i=0;i<N;i++){
		seed=1664525*seed+1013904223;
		int noise=(int)(seed>>16)%301-150;
		float t=i/48000.f;
		in[i]=noise+(i>=96000 && i<192000?220.f*sinf(6.2831853f*375*t)+125.f*sinf(6.2831853f*750*t):0);
	}
	memcpy(out,in,sizeof in); memcpy(alt,in,sizeof in);
	clock_t then=clock(); ns_process(out,N);
	printf("6s host CPU time %.4f s\n",(clock()-then)/(double)CLOCKS_PER_SEC);
	ns_begin(); for(unsigned i=0;i<N;){unsigned k=1+(i*69+3)%1111;if (k>N-i) k=N-i; ns_process(alt+i,k);i+=k;}
	assert(!memcmp(out,alt,sizeof out));assert(!ns.clips);
	for(int j=0;j<3;j++) {
		double a=0,b=0,xi=0,xo=0;
		for(int i=48000+j*96000;i<93000+j*96000;i++){
			float x=in[i],y=out[i+512],ref=sinf(6.2831853f*375*i/48000.f);
			a+=x*x;b+=y*y;xi+=ref*x;xo+=ref*y;
		}
		printf("segment %d RMS %.1f -> %.1f (%.1f dB)\n",j,sqrt(a/45000),sqrt(b/45000),10*log10(b/a));
		if(j==1){printf("375 Hz tone change %.2f dB\n",20*log10(xo/xi));assert(xo>0.72*xi);}
		else assert(b<a*.12);
	}
	ns_begin();memset(alt,0,sizeof alt);ns_process(alt,N);for(int i=0;i<N;i++)assert(!alt[i]);
	puts("PASS arbitrary buffer sizes, no clipping on test vector, silence reset");
}
