"""Shared ttk appearance for the simulation windows."""
from tkinter import ttk


def configure_operator_style(root):
    style = ttk.Style(root)
    style.theme_use('clam')
    style.configure('TLabel', font=('DejaVu Sans', 10))
    style.configure('TButton', font=('DejaVu Sans', 10), padding=7)
    style.configure('Info.TButton', font=('DejaVu Sans', 9), padding=1)
    style.configure('Treeview', rowheight=27, font=('DejaVu Sans', 10))
    style.configure('Treeview.Heading', font=('DejaVu Sans', 10, 'bold'))
