// Dear ImGui's Vulkan backend on our device (start screen and in-game menu; both draw inside the window image's
// dynamic rendering begun by vk_frame_begin).
#include <vector>

#include "imgui.h"
#include "imgui_impl_vulkan.h"

extern "C" {
#include "vk.h"
#include "record.h"
#include "dummy_depth.h"
}

// Per ImGui context (the start screen and the in-game menu each have one, and the start screen comes back after an
// in-place reboot while the menu's context lives on): the backend keeps its data in the current context.
extern "C" bool vk_imgui_backend_init(void) {
    if (ImGui::GetIO().BackendRendererUserData) return true;
    ImGui_ImplVulkan_InitInfo ii = {};
    ii.ApiVersion = g_vk.api12 ? VK_API_VERSION_1_2 : VK_API_VERSION_1_3;  // (1.2: dynamic rendering through its extension)
    ii.Instance = g_vk.inst;
    ii.PhysicalDevice = g_vk.phys;
    ii.Device = g_vk.dev;
    ii.QueueFamily = g_vk.qfam;
    ii.Queue = g_vk.queue;
    ii.DescriptorPoolSize = 512;  // (one per overlay picture: the Cheats tab alone keeps 64 item icons)
    ii.MinImageCount = 2;
    // vertex buffers rotate per image: cover frames in flight (twice: frame generation draws the menu on both frames)
    ii.ImageCount = 2 * (g_vk.sc_count > 3 ? g_vk.sc_count : 3) + 1;
    ii.MSAASamples = VK_SAMPLE_COUNT_1_BIT;
    ii.PipelineCache = g_vk.pcache;
    ii.UseDynamicRendering = true;
    ii.PipelineRenderingCreateInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO_KHR;
    ii.PipelineRenderingCreateInfo.colorAttachmentCount = 1;
    ii.PipelineRenderingCreateInfo.pColorAttachmentFormats = &g_vk.sc_format;
    if (g_vk.dummy_depth) ii.PipelineRenderingCreateInfo.depthAttachmentFormat = DUMMY_DEPTH_FORMAT;  // (the window's pass has it)
    vk_pipelines_enter();  // (it makes its pipeline in our cache)
    bool ok = ImGui_ImplVulkan_Init(&ii);
    vk_pipelines_leave();
    if (!ok) LOG("[vk] ImGui Vulkan backend init failed\n");
    return ok;
}

// The current context's fonts were made again: its font texture goes once no submitted frame can still read it, and
// the next NewFrame makes the new one.
extern "C" void vk_imgui_fonts_changed(void) {
    if (!ImGui::GetIO().BackendRendererUserData) return;
    uint64_t pending = vk_pending_seq();
    if (pending > 1) vk_wait_seq(pending - 1);
    ImGui_ImplVulkan_DestroyFontsTexture();
}

// ---- the overlays' draws through the recorder. ImGui's backend records into the frame's command buffer itself, so the
// queue thread had to wait until the recorder had made everything before it (rec_drain): with the performance overlay on
// that was at the end of every frame, ~2% of it on 4 cores, and undid the present queued behind the frame. Its draws are
// few and simple: here they are queued as the game's are. The backend keeps its pipeline to itself; a callback in a frame
// it draws reads it (vk_imgui_learn), and until then, and for the menu itself, the backend draws as before.
static VkPipeline q_pipe;
static VkPipelineLayout q_layout;
static ImGuiContext *q_ctx;  // whose they are

static void learn_cb(const ImDrawList *, const ImDrawCmd *) {
    const auto *rs = (const ImGui_ImplVulkan_RenderState *)ImGui::GetPlatformIO().Renderer_RenderState;
    if (rs) q_pipe = rs->Pipeline, q_layout = rs->PipelineLayout, q_ctx = ImGui::GetCurrentContext();
}
// (between NewFrame and Render of a frame the backend draws)
extern "C" void vk_imgui_learn(void) {
    if (q_ctx != ImGui::GetCurrentContext()) ImGui::GetForegroundDrawList()->AddCallback(learn_cb, nullptr);
}
// Whether this frame can be drawn by vk_imgui_draw_queued (its font texture is there: making it uses the queue)
extern "C" bool vk_imgui_queue_ready(void) {
    return rec_on() && q_ctx && q_ctx == ImGui::GetCurrentContext() && ImGui::GetIO().Fonts->TexID;
}
extern "C" void vk_imgui_draw_queued(void *cmd) {
    ImDrawData *dd = ImGui::GetDrawData();
    const VkCommandBuffer cb = (VkCommandBuffer)cmd;
    const int fw = (int)(dd->DisplaySize.x * dd->FramebufferScale.x), fh = (int)(dd->DisplaySize.y * dd->FramebufferScale.y);
    if (fw <= 0 || fh <= 0 || dd->TotalVtxCount <= 0) return;
    for (int n = 0; n < dd->CmdListsCount; n++)
        for (const ImDrawCmd &c : dd->CmdLists[n]->CmdBuffer)
            if (c.UserCallback) {  // (none of the overlays' has one: the backend's way for it)
                rec_drain();
                ImGui_ImplVulkan_RenderDrawData(dd, cb);
                return;
            }
    const VkViewport vp = {0, 0, (float)fw, (float)fh, 0, 1};
    const float pc[4] = {2.0f / dd->DisplaySize.x, 2.0f / dd->DisplaySize.y, -1.0f - dd->DisplayPos.x * 2.0f / dd->DisplaySize.x,
                         -1.0f - dd->DisplayPos.y * 2.0f / dd->DisplaySize.y};
    rec_CmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, q_pipe);
    rec_CmdSetViewport(cb, 0, 1, &vp);
    rec_CmdPushConstants(cb, q_layout, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof pc, pc);
    for (int n = 0; n < dd->CmdListsCount; n++) {
        const ImDrawList *dl = dd->CmdLists[n];
        if (!dl->VtxBuffer.Size || !dl->IdxBuffer.Size) continue;
        const VkSpan v = vk_transient_copy(dl->VtxBuffer.Data, (uint64_t)dl->VtxBuffer.Size * sizeof(ImDrawVert), 16);
        const VkSpan i = vk_transient_copy(dl->IdxBuffer.Data, (uint64_t)dl->IdxBuffer.Size * sizeof(ImDrawIdx), 16);
        const VkDeviceSize off = v.off;
        rec_CmdBindVertexBuffers(cb, 0, 1, &v.buf, &off);
        rec_CmdBindIndexBuffer(cb, i.buf, i.off, sizeof(ImDrawIdx) == 2 ? VK_INDEX_TYPE_UINT16 : VK_INDEX_TYPE_UINT32);
        VkDescriptorSet bound = VK_NULL_HANDLE;
        for (const ImDrawCmd &c : dl->CmdBuffer) {
            float x0 = (c.ClipRect.x - dd->DisplayPos.x) * dd->FramebufferScale.x, y0 = (c.ClipRect.y - dd->DisplayPos.y) * dd->FramebufferScale.y;
            float x1 = (c.ClipRect.z - dd->DisplayPos.x) * dd->FramebufferScale.x, y1 = (c.ClipRect.w - dd->DisplayPos.y) * dd->FramebufferScale.y;
            if (x0 < 0) x0 = 0;
            if (y0 < 0) y0 = 0;
            if (x1 > (float)fw) x1 = (float)fw;
            if (y1 > (float)fh) y1 = (float)fh;
            if (x1 <= x0 || y1 <= y0) continue;
            const VkRect2D sc = {{(int32_t)x0, (int32_t)y0}, {(uint32_t)(x1 - x0), (uint32_t)(y1 - y0)}};
            rec_CmdSetScissor(cb, 0, 1, &sc);
            const VkDescriptorSet s = (VkDescriptorSet)c.GetTexID();
            if (s != bound) rec_CmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, q_layout, 0, 1, &s, 0, nullptr);
            bound = s;
            rec_CmdDrawIndexed(cb, c.ElemCount, 1, c.IdxOffset, (int32_t)c.VtxOffset, 0);
        }
    }
    const VkRect2D all = {{0, 0}, {(uint32_t)fw, (uint32_t)fh}};
    rec_CmdSetScissor(cb, 0, 1, &all);
}

extern "C" void vk_imgui_backend_shutdown(void) {
    if (!ImGui::GetIO().BackendRendererUserData) return;
    if (q_ctx == ImGui::GetCurrentContext()) q_ctx = nullptr;
    vk_present_idle();
    rec_drain();
    vkDeviceWaitIdle(g_vk.dev);
    ImGui_ImplVulkan_Shutdown();
}

// A static RGBA8 image for ImGui (the start screen's picture, runtime/ui/splash.mm). Returns the ImTextureID; 0 when it
// couldn't be made. vk_imgui_texture_free gives it back (before the backend shuts down: its descriptor is the backend's).
struct ImGuiTex { uint64_t id; VkImage img; VkImageView view; VmaAllocation mem; };
static std::vector<ImGuiTex> g_textures;

extern "C" uint64_t vk_imgui_texture_rgba(const void *rgba, int w, int h) {
    VkImageCreateInfo ci = {VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    ci.imageType = VK_IMAGE_TYPE_2D;
    ci.format = VK_FORMAT_R8G8B8A8_UNORM;
    ci.extent = {(uint32_t)w, (uint32_t)h, 1};
    ci.mipLevels = 1;
    ci.arrayLayers = 1;
    ci.samples = VK_SAMPLE_COUNT_1_BIT;
    ci.tiling = VK_IMAGE_TILING_OPTIMAL;
    ci.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    VmaAllocationCreateInfo ai = {};
    ai.usage = VMA_MEMORY_USAGE_AUTO_PREFER_DEVICE;
    VkImage img;
    VmaAllocation mem;
    if (vmaCreateImage(g_vk.vma, &ci, &ai, &img, &mem, NULL) != VK_SUCCESS) return 0;
    VkCommandBuffer cb = vk_upload_cmd();
    vk_image_init_layout(cb, img, VK_IMAGE_ASPECT_COLOR_BIT);
    VkSpan s = vk_transient_copy(rgba, (uint64_t)w * h * 4, 16);
    VkBufferImageCopy rg = {};
    rg.bufferOffset = s.off;
    rg.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    rg.imageExtent = {(uint32_t)w, (uint32_t)h, 1};
    rec_CmdCopyBufferToImage(cb, s.buf, img, VK_IMAGE_LAYOUT_GENERAL, 1, &rg);
    rec_drain();  // (made while the menu draws, on this thread: ImGui records into the frame's buffer next, from the same pool)
    VkImageViewCreateInfo vi = {VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    vi.image = img;
    vi.viewType = VK_IMAGE_VIEW_TYPE_2D;
    vi.format = VK_FORMAT_R8G8B8A8_UNORM;
    vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    VkImageView view;
    if (vkCreateImageView(g_vk.dev, &vi, NULL, &view) != VK_SUCCESS) return 0;
    uint64_t id = (uint64_t)ImGui_ImplVulkan_AddTexture(vk_default_sampler(true), view, VK_IMAGE_LAYOUT_GENERAL);
    if (!id) { vkDestroyImageView(g_vk.dev, view, NULL); return 0; }  // (no descriptor left: rare, the image is left)
    g_textures.push_back({id, img, view, mem});
    return id;
}

extern "C" void vk_imgui_texture_free(uint64_t id) {
    for (size_t i = 0; i < g_textures.size(); i++) {
        if (g_textures[i].id != id) continue;
        vk_present_idle();  // (the wait below has the queue to itself: frame generation presents on a thread of its own)
        rec_drain();
        vkDeviceWaitIdle(g_vk.dev);  // (a frame in flight may still draw it)
        ImGui_ImplVulkan_RemoveTexture((VkDescriptorSet)id);
        vkDestroyImageView(g_vk.dev, g_textures[i].view, NULL);
        vmaDestroyImage(g_vk.vma, g_textures[i].img, g_textures[i].mem);
        g_textures.erase(g_textures.begin() + i);
        return;
    }
}
