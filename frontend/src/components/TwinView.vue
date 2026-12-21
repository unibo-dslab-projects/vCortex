<script setup lang="ts">
import { onBeforeUnmount, reactive, ref, shallowRef, useTemplateRef } from 'vue'
import type { Vector3 } from 'three'
import SceneCanvas from '@/components/SceneCanvas.vue'
import ViewTools from '@/components/ViewTools.vue'
import TwinJsonScene from '@/components/renderers/TwinJsonScene.vue'
import { openTwinSocket } from '@/services/twinSocket'
import { mapBoxToThree, type ViewMode } from '@/scene/view'

const scene = useTemplateRef('scene')
const payload = shallowRef<string | null>(null)
const floorZ = ref(0)
const mode = ref<ViewMode>('iso')
const look = reactive({ wireframe: false })
const dimensions = ref(true)
const objectLabels = ref(false)

let bounds: [Vector3, Vector3] | null = null
let framed = false

const view = (next: ViewMode) => {
  mode.value = next
  if (bounds) scene.value?.frame(mapBoxToThree(...bounds), next)
}

const onBounds = (min: Vector3, max: Vector3, floor: number) => {
  bounds = [min.clone(), max.clone()]
  floorZ.value = floor
  // only the first twin moves the camera: later runs must not undo the user's view
  if (!framed) view(mode.value)
  framed = true
}

const close = openTwinSocket((data) => {
  payload.value = data
  // the next twin may be another map: let it frame the camera again
  if (!data) {
    bounds = null
    framed = false
  }
})
onBeforeUnmount(close)
</script>

<template>
  <section class="panel">
    <header>
      <span class="panel-title"><span class="dot" :class="{ on: payload }" />Digital twin</span>
    </header>

    <div class="stage">
      <SceneCanvas ref="scene" :floor-z="floorZ">
        <TwinJsonScene
          v-if="payload"
          :payload="payload"
          :look="look"
          :dimensions="dimensions"
          :object-labels="objectLabels"
          @bounds="onBounds"
        />
      </SceneCanvas>

      <ViewTools :mode="mode" @view="view" />

      <p v-if="!payload" class="empty">Waiting for the first model run…</p>

      <div class="scale hint"><i />grid 0.5 m · line 1 m</div>

      <div class="look" role="toolbar" aria-label="Display">
        <button
          class="chip"
          :class="{ active: look.wireframe }"
          :aria-pressed="look.wireframe"
          @click="look.wireframe = !look.wireframe"
        >
          Wireframe
        </button>
        <button
          class="chip"
          :class="{ active: dimensions }"
          :aria-pressed="dimensions"
          @click="dimensions = !dimensions"
        >
          Dimensions
        </button>
        <button
          class="chip"
          :class="{ active: objectLabels }"
          :aria-pressed="objectLabels"
          @click="objectLabels = !objectLabels"
        >
          Objects
        </button>
      </div>
    </div>
  </section>
</template>

<style scoped>
.panel {
  display: flex;
  flex-direction: column;
  min-width: 0;
  min-height: 0;
  background: var(--panel);
}

header {
  display: flex;
  align-items: center;
  gap: 16px;
  height: 36px;
  padding: 0 12px;
  border-bottom: 1px solid var(--line);
}

.stage {
  position: relative;
  flex: 1;
  min-height: 0;
}

.empty {
  position: absolute;
  inset: 0;
  display: grid;
  place-items: center;
  margin: 0;
  color: var(--text-faint);
  pointer-events: none;
}

.scale {
  position: absolute;
  left: 12px;
  bottom: 14px;
  display: flex;
  align-items: center;
  gap: 8px;
  font-size: 10px;
}

.scale i {
  width: 32px;
  height: 2px;
  background: var(--accent);
}

.look {
  position: absolute;
  right: 10px;
  bottom: 10px;
  display: flex;
  gap: 4px;
  padding: 4px;
  border: 1px solid var(--line-strong);
  border-radius: 4px;
  background: rgb(15 22 29 / 0.9);
}

.look .chip {
  font-size: 11px;
}
</style>
