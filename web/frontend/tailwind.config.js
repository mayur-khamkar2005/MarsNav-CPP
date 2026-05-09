/** @type {import('tailwindcss').Config} */
export default {
  content: [
    "./index.html",
    "./src/**/*.{js,ts,jsx,tsx}",
  ],
  darkMode: 'class',
  theme: {
    extend: {
      colors: {
        mars: { 900: '#0b0f12', 800: '#11161a', 700: '#151b21', 600: '#1a222b', 500: '#2d3945' },
        accent: { blue: '#58a6ff', green: '#4fd37d', yellow: '#f5c542', red: '#ff6b8a' }
      }
    },
  },
  plugins: [],
}
