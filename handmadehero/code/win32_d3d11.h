#pragma once

using Microsoft::WRL::ComPtr;

// Owned by WinMain. None of these pointers cross the hot-reloaded DLL boundary.
struct win32_d3d11
{
    ComPtr<ID3D11Device> Device;
    ComPtr<ID3D11DeviceContext> Context;
    ComPtr<IDXGISwapChain> Swap;
    ComPtr<ID3D11RenderTargetView> Target;
    ComPtr<ID3D11Texture2D> Frame;
    ComPtr<ID3D11ShaderResourceView> View;
    ComPtr<ID3D11VertexShader> VS;
    ComPtr<ID3D11PixelShader> PS;
    ComPtr<ID3D11SamplerState> Sampler;
    int Width, Height;
};

internal HRESULT
Win32CreateTarget(win32_d3d11 &D, int Width, int Height)
{
    if(D.Target && Width == D.Width && Height == D.Height) return S_OK;
    if(D.Target)
    {
        D.Context->OMSetRenderTargets(0, nullptr, nullptr);
        D.Target.Reset();
        HRESULT Hr = D.Swap->ResizeBuffers(0, Width, Height, DXGI_FORMAT_UNKNOWN, 0);
        if(FAILED(Hr)) return Hr;
    }

    ComPtr<ID3D11Texture2D> Back;
    HRESULT Hr = D.Swap->GetBuffer(0, IID_PPV_ARGS(Back.GetAddressOf()));
    if(FAILED(Hr)) return Hr;
    Hr = D.Device->CreateRenderTargetView(Back.Get(), nullptr, &D.Target);
    if(FAILED(Hr)) return Hr;
    D.Width = Width;
    D.Height = Height;
    return S_OK;
}

// Embed the first shader so the executable has no working-directory dependency.
constexpr char PresentShader[] = R"HLSL(
struct vertex { float4 Position : SV_Position; float2 UV : TEXCOORD0; };
vertex VSMain(uint ID : SV_VertexID)
{
    // Oversized triangle with UVs (0,0), (2,0), (0,2). Clip to the viewport.
    vertex V;
    V.UV = float2((ID << 1) & 2, ID & 2);
    V.Position = float4(V.UV * float2(2, -2) + float2(-1, 1), 0, 1);
    return V;
}

Texture2D Frame : register(t0);
SamplerState FrameSampler : register(s0);
float4 PSMain(vertex V) : SV_Target
{
    // The high byte in the software renderer is padding, not alpha.
    return float4(Frame.Sample(FrameSampler, V.UV).rgb, 1);
}
)HLSL";

internal HRESULT
Win32CompilePresentShader(const char *Entry, const char *Profile, ID3DBlob **Code)
{
    ComPtr<ID3DBlob> Errors;
    HRESULT Hr = D3DCompile(PresentShader, sizeof(PresentShader) - 1, "PresentShader",
                            nullptr, nullptr, Entry, Profile, D3DCOMPILE_ENABLE_STRICTNESS,
                            0, Code, &Errors);
    if(Errors) OutputDebugStringA((const char *)Errors->GetBufferPointer());
    return Hr;
}

internal HRESULT
Win32InitializeD3D11(win32_d3d11 &D, HWND Window, const win32_off_screen_buffer &Source,
                     int Width, int Height, D3D_DRIVER_TYPE Driver)
{
    DXGI_SWAP_CHAIN_DESC Desc = {};
    Desc.BufferDesc.Width = Width;
    Desc.BufferDesc.Height = Height;
    Desc.BufferDesc.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    Desc.SampleDesc.Count = 1;
    Desc.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    Desc.BufferCount = 2;
    Desc.OutputWindow = Window;
    Desc.Windowed = TRUE;
    // Blt model permits alternating GDI and D3D presentation on this same HWND.
    Desc.SwapEffect = DXGI_SWAP_EFFECT_DISCARD;
    D3D_FEATURE_LEVEL Levels[] = {D3D_FEATURE_LEVEL_11_0, D3D_FEATURE_LEVEL_10_1, D3D_FEATURE_LEVEL_10_0};
    HRESULT Hr = D3D11CreateDeviceAndSwapChain(nullptr, Driver, nullptr, D3D11_CREATE_DEVICE_BGRA_SUPPORT,
                                               Levels, ArrayCount(Levels), D3D11_SDK_VERSION,
                                               &Desc, &D.Swap, &D.Device, nullptr, &D.Context);
    if(FAILED(Hr)) return Hr;
    ComPtr<IDXGIFactory> Factory;
    Hr = D.Swap->GetParent(IID_PPV_ARGS(Factory.GetAddressOf()));
    if(FAILED(Hr)) return Hr;
    Factory->MakeWindowAssociation(Window, DXGI_MWA_NO_ALT_ENTER);
    Hr = Win32CreateTarget(D, Width, Height);
    if(FAILED(Hr)) return Hr;

    D3D11_TEXTURE2D_DESC Texture = {};
    Texture.Width = Source.Width;
    Texture.Height = Source.Height;
    Texture.MipLevels = Texture.ArraySize = Texture.SampleDesc.Count = 1;
    Texture.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    Texture.Usage = D3D11_USAGE_DEFAULT;
    Texture.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    Hr = D.Device->CreateTexture2D(&Texture, nullptr, &D.Frame);
    if(FAILED(Hr)) return Hr;
    Hr = D.Device->CreateShaderResourceView(D.Frame.Get(), nullptr, &D.View);
    if(FAILED(Hr)) return Hr;

    D3D11_SAMPLER_DESC Sampler = {};
    Sampler.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
    Sampler.AddressU = Sampler.AddressV = Sampler.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    Sampler.ComparisonFunc = D3D11_COMPARISON_NEVER;
    Sampler.MaxAnisotropy = 1;
    Hr = D.Device->CreateSamplerState(&Sampler, &D.Sampler);
    if(FAILED(Hr)) return Hr;

    ComPtr<ID3DBlob> VS, PS;
    Hr = Win32CompilePresentShader("VSMain", "vs_4_0", &VS);
    if(FAILED(Hr)) return Hr;
    Hr = Win32CompilePresentShader("PSMain", "ps_4_0", &PS);
    if(FAILED(Hr)) return Hr;
    Hr = D.Device->CreateVertexShader(VS->GetBufferPointer(), VS->GetBufferSize(), nullptr, &D.VS);
    if(FAILED(Hr)) return Hr;
    return D.Device->CreatePixelShader(PS->GetBufferPointer(), PS->GetBufferSize(), nullptr, &D.PS);
}

internal void
Win32DrawFrame(win32_d3d11 &D, const win32_off_screen_buffer &Source)
{
    ID3D11DeviceContext *C = D.Context.Get();
    C->UpdateSubresource(D.Frame.Get(), 0, nullptr, Source.Memory, Source.Pitch, 0);
    D3D11_VIEWPORT Viewport = {0, 0, (float)D.Width, (float)D.Height, 0, 1};
    C->RSSetViewports(1, &Viewport);
    C->OMSetRenderTargets(1, D.Target.GetAddressOf(), nullptr);
    C->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    C->VSSetShader(D.VS.Get(), nullptr, 0);
    C->PSSetShader(D.PS.Get(), nullptr, 0);
    C->PSSetShaderResources(0, 1, D.View.GetAddressOf());
    C->PSSetSamplers(0, 1, D.Sampler.GetAddressOf());
    C->Draw(3, 0);
    ID3D11ShaderResourceView *Unbound = nullptr;
    C->PSSetShaderResources(0, 1, &Unbound);
}

internal void
Win32ShutdownD3D11(win32_d3d11 &D)
{
    if(D.Context)
    {
        D.Context->ClearState();
        D.Context->Flush();
    }
    D = {};
}

#if HANDMADE_INTERNAL
// Only run on demand. Mapping a staging copy forces a CPU/GPU synchronization.
internal HRESULT
Win32CheckFrame(win32_d3d11 &D, const win32_off_screen_buffer &Source, int Scale)
{
    HRESULT Hr = Win32CreateTarget(D, Source.Width / Scale, Source.Height / Scale);
    if(FAILED(Hr)) return Hr;
    Win32DrawFrame(D, Source);
    ComPtr<ID3D11Texture2D> Back, Copy;
    Hr = D.Swap->GetBuffer(0, IID_PPV_ARGS(Back.GetAddressOf()));
    if(FAILED(Hr)) return Hr;
    D3D11_TEXTURE2D_DESC Desc;
    Back->GetDesc(&Desc);
    Desc.Usage = D3D11_USAGE_STAGING;
    Desc.BindFlags = Desc.MiscFlags = 0;
    Desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    Hr = D.Device->CreateTexture2D(&Desc, nullptr, &Copy);
    if(FAILED(Hr)) return Hr;
    D.Context->CopyResource(Copy.Get(), Back.Get());
    D3D11_MAPPED_SUBRESOURCE Mapped;
    Hr = D.Context->Map(Copy.Get(), 0, D3D11_MAP_READ, 0, &Mapped);
    if(FAILED(Hr)) return Hr;
    bool Match = true;
    for(int Y = 0; Y < D.Height && Match; ++Y)
    {
        const uint8 *Row = (uint8 *)Mapped.pData + Y * Mapped.RowPitch;
        const uint8 *Src = (uint8 *)Source.Memory + Y * Scale * Source.Pitch;
        for(int X = 0; X < D.Width && Match; ++X)
        {
            Match = Row[4 * X + 3] == 255;
            for(int C = 0; C < 3 && Match; ++C)
            {
                const uint8 *P = Src + 4 * X * Scale + C;
                int Value = Row[4 * X + C];
                if(Scale == 1) Match = Value == P[0];
                else
                {
                    int Sum = P[0] + P[4] + P[Source.Pitch] + P[Source.Pitch + 4];
                    Match = abs(Value * 4 - Sum) <= 4;
                }
            }
        }
    }
    D.Context->Unmap(Copy.Get(), 0);
    return Match ? D.Swap->Present(0, 0) : E_FAIL;
}
#endif
