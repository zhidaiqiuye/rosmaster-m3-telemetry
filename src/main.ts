import { createApp } from 'vue'
import ElementPlus from 'element-plus'
import 'element-plus/dist/index.css'
import 'element-plus/theme-chalk/dark/css-vars.css'
import './styles/design-tokens.css'
import { initTheme } from './composables/useTheme'
import App from './App.vue'

initTheme()
createApp(App).use(ElementPlus).mount('#app')
